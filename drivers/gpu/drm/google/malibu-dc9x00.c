// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/limits.h>
#include <linux/malibu-cpm.h>
#include <linux/malibu-sgia.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include <dt-bindings/clock/google,malibu-cpm-io.h>

#define MALIBU_DC9X00_BASE	0x0f600000
#define MALIBU_BE_MUX_ADDR	0x0f6d4004
#define MALIBU_BE_SGIA_BASE	0x0f46e020
#define MALIBU_BE_IRQ_ENABLE	0x0f680004
#define MALIBU_BE_IRQ_PENDING	0x0f680008
#define MALIBU_BE_IRQ_OVERFLOW	0x0f680014
#define MALIBU_BE_ISOLATION	0x0f680248

struct malibu_dc9x00 {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct device *dev;

	void __iomem *be_enable;
	void __iomem *be_pending;
	void __iomem *be_overflow;
	/* The stock dc_hw_enable_frame_irqs updates the enable word under an IRQ-safe lock. */
	spinlock_t be_lock;
	int irq;
	bool be_armed;
	/* The one runtime PM reference held on the BE supplier while claimed. */
	bool be_vote;
	/* Also tells remove()/shutdown() that mode_config is initialised. */
	bool kms_registered;

	/* the last committed primary plane, for the first hardware frame */
	u64 addr;
	u32 pitch;
	u32 width;
	u32 height;
	u64 frames;
};

static bool sample_be_csr;
module_param(sample_be_csr, bool, 0400);
MODULE_PARM_DESC(sample_be_csr,
		 "Sample the Grizzly BE output mux once at probe; needs display_be_selector4_gate=1 in clk-google-malibu-cpm and is refused with display_wrapper=1");

static bool sample_be_irq;
module_param(sample_be_irq, bool, 0400);
MODULE_PARM_DESC(sample_be_irq, "Qualify the Grizzly BE frame-start bank once with the leaf masked");

static bool kms;
module_param(kms, bool, 0644);
MODULE_PARM_DESC(kms, "Register a DRM device with one Grizzly pipe (offline, no MMIO)");

static int malibu_dc9x00_check_be_layout(struct platform_device *pdev, int irq, u32 end)
{
	struct irq_data *irq_data = irq_get_irq_data(irq);
	struct device *dev = &pdev->dev;
	struct resource *res;

	if (!dev->pm_domain)
		return -ENODEV;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != MALIBU_DC9X00_BASE ||
	    res->end + 1 < end + sizeof(u32))
		return -EINVAL;

	if (!irq_data || irqd_to_hwirq(irq_data) != MALIBU_SGIA_BE_FRAME_START || !irq_data->domain)
		return -EINVAL;
	if (!of_device_is_compatible(irq_domain_get_of_node(irq_data->domain),
				     "google,malibu-level-sgia"))
		return -EINVAL;
	return 0;
}

/* The readback after every write is the only ordering: it returns once the write landed. */
static void malibu_dc9x00_be_enable(struct malibu_dc9x00 *dc, bool enable)
{
	unsigned long flags;
	u32 value;

	spin_lock_irqsave(&dc->be_lock, flags);
	value = readl(dc->be_enable);
	if (enable)
		value |= BIT(0);
	else
		value &= ~BIT(0);
	writel(value, dc->be_enable);
	readl(dc->be_enable);
	spin_unlock_irqrestore(&dc->be_lock, flags);
}

/* Bit 0 into a write-one-to-clear latch, sibling bits untouched. */
static void malibu_dc9x00_be_ack(void __iomem *latch)
{
	writel(BIT(0), latch);
	readl(latch);
}

static int malibu_dc9x00_be_expect(struct device *dev, const char *step, u32 value,
				   bool set)
{
	if (!!(value & BIT(0)) != set) {
		dev_err(dev, "BE IRQ %s: bit 0 readback 0x%08x\n", step, value);
		return -EIO;
	}
	return 0;
}

/* Stop the owned source, then drop both owned latches. */
static void malibu_dc9x00_be_disarm(struct malibu_dc9x00 *dc)
{
	malibu_dc9x00_be_enable(dc, false);
	malibu_dc9x00_be_ack(dc->be_pending);
	malibu_dc9x00_be_ack(dc->be_overflow);
}

/*
 * Give back what a claim took: mask the leaf and drain it, stop the owned
 * source, then drop the vote. Both flags are per device and cleared here, so
 * remove() and every probe error after a sample share this one exit.
 */
static void malibu_dc9x00_release_be(struct malibu_dc9x00 *dc)
{
	if (dc->be_armed) {
		disable_irq(dc->irq);
		malibu_dc9x00_be_disarm(dc);
		dc->be_armed = false;
	}

	if (dc->be_vote) {
		dc->be_vote = false;
		pm_runtime_put_sync(dc->dev);
	}
}

/*
 * Guard the Grizzly leaf, then take and verify the AP votes: the BE register
 * bus needs wrapper and BE power, and the leaf has to stay masked so an
 * unmask cannot latch the source behind our back. Leaves the vote held for
 * the caller, and drops the CPM reference before returning success.
 */
static int malibu_dc9x00_be_claim(struct platform_device *pdev, int irq)
{
	struct irq_data *irq_data = irq_get_irq_data(irq);
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);
	struct platform_device *cpm, *sgia;
	struct of_phandle_args domain;
	struct resource *sgia_res;
	struct device *dev = &pdev->dev;
	bool masked;
	int ret;

	/* Only the BE SGIA of the two same-compatible aggregators owns input 4. */
	if (!irq_data || !irq_data->domain)
		return -EINVAL;
	sgia = of_find_device_by_node(irq_domain_get_of_node(irq_data->domain));
	if (!sgia)
		return -ENODEV;
	sgia_res = platform_get_resource(sgia, IORESOURCE_MEM, 0);
	ret = sgia_res && sgia_res->start == MALIBU_BE_SGIA_BASE ? 0 : -EINVAL;
	put_device(&sgia->dev);
	if (ret)
		return ret;

	/* The layout, including the window bound, was checked in probe. */
	ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells", 0, &domain);
	if (ret)
		return ret;
	cpm = NULL;
	if (domain.args_count == 1 && domain.args[0] == MALIBU_CPM_PD_DPU_BE)
		cpm = of_find_device_by_node(domain.np);
	of_node_put(domain.np);
	if (!cpm)
		return -ENODEV;

	/* Both samplers may claim; one reference serves the whole probe. */
	if (!dc->be_vote) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			goto put_cpm;
		dc->be_vote = true;
	}

	ret = malibu_cpm_check_be_csr(&cpm->dev);
	if (ret)
		goto release_vote;
	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked);
	if (ret)
		goto release_vote;
	if (!masked) {
		ret = -EBUSY;
		goto release_vote;
	}

	/* Nothing below uses the supplier, so its reference goes first. */
	put_device(&cpm->dev);
	return 0;

release_vote:
	malibu_dc9x00_release_be(dc);
put_cpm:
	put_device(&cpm->dev);
	return ret;
}

static int malibu_dc9x00_sample_be_csr(struct platform_device *pdev, int irq)
{
	struct device *dev = &pdev->dev;
	void __iomem *mux;
	u32 value;
	int ret;

	ret = malibu_dc9x00_be_claim(pdev, irq);
	if (ret)
		return ret;

	mux = devm_ioremap(dev, MALIBU_BE_MUX_ADDR, sizeof(value));
	if (!mux)
		return -ENOMEM;

	dev_info(dev, "be-csr: initial read of 0x%08x, frame-start irq %d verified masked\n",
		 MALIBU_BE_MUX_ADDR, irq);
	value = readl(mux);
	dev_info(dev, "be-csr: raw=0x%08x mono_ns=%llu\n", value, ktime_get_mono_fast_ns());

	/* The vote stays held across the driver core's runtime PM get/put at unbind. */
	return 0;
}

/*
 * Qualify the BE frame-start bank with the Linux leaf still masked, as the
 * hardware log asks: drop the stale owned bits without touching the sibling
 * ones, then enable only the owned source with an ordered readback.
 *
 * Arming latches pending bits. The handler clears bit 0's; an unmask only
 * writes the SGIA enable word and clears nothing, and whether the sibling
 * pending bits the arm preserves have an owner is unknown.
 *
 * The whole DC9x00 aperture is one DT resource, validated above, so plain
 * devm_ioremap() of the offsets is enough here.
 */
static int malibu_dc9x00_sample_be_irq(struct platform_device *pdev, int irq)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;
	void __iomem *isolation;
	u32 enable, pending, overflow;
	int ret;

	ret = malibu_dc9x00_be_claim(pdev, irq);
	if (ret)
		return ret;

	dc->be_enable = devm_ioremap(dev, MALIBU_BE_IRQ_ENABLE, sizeof(u32));
	dc->be_pending = devm_ioremap(dev, MALIBU_BE_IRQ_PENDING, sizeof(u32));
	dc->be_overflow = devm_ioremap(dev, MALIBU_BE_IRQ_OVERFLOW, sizeof(u32));
	isolation = devm_ioremap(dev, MALIBU_BE_ISOLATION, sizeof(u32));
	if (!dc->be_enable || !dc->be_pending || !dc->be_overflow || !isolation)
		return -ENOMEM;

	enable = readl(dc->be_enable);
	pending = readl(dc->be_pending);
	overflow = readl(dc->be_overflow);
	dev_info(dev, "BE IRQ initial enable=0x%08x pending=0x%08x overflow=0x%08x isolation=0x%08x\n",
		 enable, pending, overflow, readl(isolation));
	if (enable == U32_MAX) {
		ret = -EIO;
		goto release;
	}

	malibu_dc9x00_be_enable(dc, false);
	enable = readl(dc->be_enable);
	dev_dbg(dev, "BE IRQ source disabled enable=0x%08x\n", enable);
	ret = malibu_dc9x00_be_expect(dev, "disable", enable, false);
	if (ret)
		goto release;

	malibu_dc9x00_be_ack(dc->be_pending);
	pending = readl(dc->be_pending);
	dev_dbg(dev, "BE IRQ pending acked, pending=0x%08x\n", pending);
	ret = malibu_dc9x00_be_expect(dev, "pending", pending, false);
	if (ret)
		goto release;

	malibu_dc9x00_be_ack(dc->be_overflow);
	overflow = readl(dc->be_overflow);
	dev_dbg(dev, "BE IRQ overflow acked, overflow=0x%08x\n", overflow);
	ret = malibu_dc9x00_be_expect(dev, "overflow", overflow, false);
	if (ret)
		goto release;

	malibu_dc9x00_be_enable(dc, true);
	dc->be_armed = true;
	enable = readl(dc->be_enable);
	dev_dbg(dev, "BE IRQ source enabled enable=0x%08x\n", enable);
	if (enable == U32_MAX || !enable) {
		dev_err(dev, "BE IRQ enable word does not read back\n");
		ret = -EIO;
		goto release;
	}
	ret = malibu_dc9x00_be_expect(dev, "enable", enable, true);
	if (ret)
		goto release;

	dev_info(dev, "BE IRQ armed enable=0x%08x pending=0x%08x overflow=0x%08x\n",
		 readl(dc->be_enable), readl(dc->be_pending),
		 readl(dc->be_overflow));
	return 0;

release:
	malibu_dc9x00_release_be(dc);
	return ret;
}

static irqreturn_t malibu_dc9x00_frame_start(int irq, void *data)
{
	struct malibu_dc9x00 *dc = data;
	bool handled = false;
	u32 pending, overflow;

	/* Nothing is mapped or armed without the bank sample. */
	if (!dc->be_pending)
		return IRQ_NONE;

	pending = readl(dc->be_pending);
	if (!(pending & BIT(0))) {
		dev_dbg(dc->dev, "frame-start irq %d pending=0x%08x not ours\n",
			irq, pending);
	} else {
		/* Acknowledge primary bit 0 before returning an event. */
		malibu_dc9x00_be_ack(dc->be_pending);
		handled = true;
		dev_info_once(dc->dev, "frame-start irq %d first event handled\n",
			      irq);
		dev_dbg(dc->dev, "frame-start irq %d pending=0x%08x acknowledged\n",
			irq, pending);
	}

	/*
	 * The input is level: it stays asserted until every source latch is
	 * cleared. An overflow ack is still work, so it counts as handled and
	 * leaves the spurious counter and the disable depth alone.
	 */
	overflow = readl(dc->be_overflow);
	if (overflow & BIT(0)) {
		malibu_dc9x00_be_ack(dc->be_overflow);
		dev_dbg(dc->dev, "frame-start irq %d overflow=0x%08x acknowledged\n",
			irq, overflow);
		handled = true;
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * Offline KMS scaffold: one primary plane, CRTC and encoder over a fixed
 * mode. No display engine MMIO and no DSI0 host or PHY register is touched
 * yet, so enable/update only record what a later step has to program.
 *
 * No private crtc/plane state is kept: the helper falls back to the generic
 * drm_atomic_helper_* hooks when they are NULL.
 */

/*
 * D1 single-scan candidate: 1080x2410 at 120 Hz, clock and totals from the
 * panel row (see the offline frame plan). Only the 358680 kHz clock and the
 * 1220x2450 totals are recorded; the porch split is a candidate, with the
 * front porch and sync widths of the panel's 1280x2856 sibling row and the
 * rest as back porch. The doubled-clock vscan=2 row and the 1280x2856
 * timings are not pinned yet.
 */
static const struct drm_display_mode malibu_grizzly_mode = {
	.clock = 358680,
	.hdisplay = 1080,
	.hsync_start = 1080 + 80,
	.hsync_end = 1080 + 80 + 24,
	.htotal = 1220,
	.vdisplay = 2410,
	.vsync_start = 2410 + 12,
	.vsync_end = 2410 + 12 + 4,
	.vtotal = 2450,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static dma_addr_t malibu_dc9x00_fb_addr(struct drm_framebuffer *fb,
					struct drm_plane_state *state)
{
	return drm_fb_dma_get_gem_addr(fb, state, 0);
}

static enum drm_mode_status
malibu_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
		       const struct drm_display_mode *mode)
{
	const struct drm_display_mode *fixed = &malibu_grizzly_mode;

	if (mode->clock != fixed->clock)
		return MODE_NOCLOCK;

	if (drm_mode_vrefresh(mode) != 120)
		return MODE_BAD;

	if (mode->hdisplay != fixed->hdisplay ||
	    mode->htotal != fixed->htotal ||
	    mode->vdisplay != fixed->vdisplay ||
	    mode->vtotal != fixed->vtotal)
		return MODE_BAD;

	return MODE_OK;
}

static int malibu_pipe_check(struct drm_simple_display_pipe *pipe,
			     struct drm_plane_state *plane_state,
			     struct drm_crtc_state *crtc_state)
{
	const struct drm_display_mode *mode = &crtc_state->mode;
	const struct drm_framebuffer *fb = plane_state->fb;

	/*
	 * The single-entry format list already pins XRGB8888 and
	 * DRM_PLANE_NO_SCALING in the helper already rejects a scaled plane:
	 * both tests below are belt and braces.
	 */
	if (!fb || fb->format->format != DRM_FORMAT_XRGB8888)
		return -EINVAL;

	/* the FE fetch granularity is 32 bytes */
	if (fb->pitches[0] % 32)
		return -EINVAL;

	if (fb->width != mode->hdisplay || fb->height != mode->vdisplay)
		return -EINVAL;

	return 0;
}

static void malibu_pipe_enable(struct drm_simple_display_pipe *pipe,
			       struct drm_crtc_state *crtc_state,
			       struct drm_plane_state *plane_state)
{
	struct malibu_dc9x00 *dc = container_of(pipe, struct malibu_dc9x00, pipe);

	/* log the first frame of every enable, not just of the first one */
	dc->frames = 0;
	dev_dbg(dc->dev, "enabled %ux%u at %u Hz\n", crtc_state->mode.hdisplay,
		crtc_state->mode.vdisplay, drm_mode_vrefresh(&crtc_state->mode));
}

static void malibu_pipe_disable(struct drm_simple_display_pipe *pipe)
{
}

static void malibu_pipe_update(struct drm_simple_display_pipe *pipe,
			       struct drm_plane_state *old_state)
{
	struct malibu_dc9x00 *dc = container_of(pipe, struct malibu_dc9x00, pipe);
	struct drm_plane_state *state = pipe->plane.state;
	struct drm_framebuffer *fb = state->fb;

	/*
	 * The simple pipe has no atomic_disable, so this also runs with the
	 * plane off, or after the active fb was removed under us
	 * (drm_framebuffer_remove(), drm_atomic_helper_shutdown()). There is
	 * nothing to fetch then; drop the record so no stale address is kept.
	 */
	if (!fb) {
		dc->addr = 0;
		dc->pitch = 0;
		dc->width = 0;
		dc->height = 0;
		return;
	}

	dc->pitch = fb->pitches[0];
	dc->width = fb->width;
	dc->height = fb->height;
	dc->addr = malibu_dc9x00_fb_addr(fb, state);
	if (!dc->frames++)
		dev_dbg(dc->dev, "first frame addr=0x%016llx pitch=%u %ux%u\n",
			dc->addr, dc->pitch, dc->width, dc->height);
}

static int malibu_pipe_prepare_fb(struct drm_simple_display_pipe *pipe,
				  struct drm_plane_state *plane_state)
{
	/*
	 * Nothing to do: the buffer is a DMA GEM object and the fetch address
	 * is read from it at update time. This skips the helper's wait on the
	 * object's shared fences, which is a different wait from vblank
	 * completion; the pipe has neither yet.
	 */
	return 0;
}

static const struct drm_simple_display_pipe_funcs malibu_pipe_funcs = {
	.mode_valid = malibu_pipe_mode_valid,
	.enable = malibu_pipe_enable,
	.disable = malibu_pipe_disable,
	.check = malibu_pipe_check,
	.update = malibu_pipe_update,
	.prepare_fb = malibu_pipe_prepare_fb,
};

static int malibu_connector_get_modes(struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &malibu_grizzly_mode);
	if (!mode)
		return 0;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_connector_helper_funcs malibu_connector_helper_funcs = {
	.get_modes = malibu_connector_get_modes,
};

static const struct drm_connector_funcs malibu_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const u32 malibu_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static const struct drm_mode_config_funcs malibu_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static int malibu_dc9x00_kms_init(struct malibu_dc9x00 *dc)
{
	struct drm_device *drm = &dc->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = malibu_grizzly_mode.hdisplay;
	drm->mode_config.max_width = malibu_grizzly_mode.hdisplay;
	drm->mode_config.min_height = malibu_grizzly_mode.vdisplay;
	drm->mode_config.max_height = malibu_grizzly_mode.vdisplay;
	drm->mode_config.funcs = &malibu_mode_config_funcs;

	/* The panel is DSI; the DSI0 host is a later step. */
	ret = drmm_connector_init(drm, &dc->connector, &malibu_connector_funcs,
				  DRM_MODE_CONNECTOR_DSI, NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&dc->connector, &malibu_connector_helper_funcs);

	/*
	 * NULL modifiers: LINEAR only, which is what the FE fetch path
	 * supports.
	 */
	ret = drm_simple_display_pipe_init(drm, &dc->pipe, &malibu_pipe_funcs,
					   malibu_formats,
					   ARRAY_SIZE(malibu_formats), NULL,
					   &dc->connector);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

DEFINE_DRM_GEM_DMA_FOPS(malibu_dc9x00_fops);

static const struct drm_driver malibu_dc9x00_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &malibu_dc9x00_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	.name = "malibu-dc9x00",
	.desc = "Google Malibu DC9x00 KMS pipe scaffold",
	.major = 0,
	.minor = 1,
};

static int malibu_dc9x00_kms_register(struct malibu_dc9x00 *dc)
{
	struct drm_device *drm = &dc->drm;
	int ret;

	/*
	 * The BE fetches below 4 GiB. The mask is only set on this path, so the
	 * first real fetch step has to set it for itself should it ever run
	 * without kms.
	 */
	ret = dma_set_mask_and_coherent(dc->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = malibu_dc9x00_kms_init(dc);
	if (ret)
		return ret;

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	dc->kms_registered = true;
	dev_info(dc->dev, "registered offline KMS pipe on minor %d, %ux%u at %u Hz\n",
		 drm->primary->index, malibu_grizzly_mode.hdisplay,
		 malibu_grizzly_mode.vdisplay,
		 drm_mode_vrefresh(&malibu_grizzly_mode));

	return 0;
}

static int malibu_dc9x00_probe(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc;
	struct device *dev = &pdev->dev;
	int irq, ret;

	dc = devm_drm_dev_alloc(dev, &malibu_dc9x00_drm_driver,
				struct malibu_dc9x00, drm);
	if (IS_ERR(dc))
		return PTR_ERR(dc);
	dc->dev = dev;
	spin_lock_init(&dc->be_lock);
	platform_set_drvdata(pdev, dc);

	irq = platform_get_irq_byname(pdev, "frame-start");
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get frame-start IRQ\n");
	dc->irq = irq;

	ret = devm_request_irq(dev, irq, malibu_dc9x00_frame_start,
			       IRQF_NO_AUTOEN, dev_name(dev), dc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reserve frame-start IRQ\n");

	dev_info(dev, "frame-start IRQ %d reserved and masked\n", irq);
	if (!sample_be_csr && !sample_be_irq && !kms)
		return 0;

	if (sample_be_csr || sample_be_irq) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

		ret = malibu_dc9x00_check_be_layout(pdev, irq,
						    sample_be_irq ? MALIBU_BE_ISOLATION :
								    MALIBU_BE_MUX_ADDR);
		if (ret)
			return dev_err_probe(dev, ret, "unexpected BE layout\n");
	}

	if (sample_be_csr) {
		ret = malibu_dc9x00_sample_be_csr(pdev, irq);
		if (ret) {
			malibu_dc9x00_release_be(dc);
			return dev_err_probe(dev, ret, "BE CSR guard failed\n");
		}
	}
	if (sample_be_irq) {
		ret = malibu_dc9x00_sample_be_irq(pdev, irq);
		if (ret) {
			malibu_dc9x00_release_be(dc);
			return dev_err_probe(dev, ret, "BE IRQ bank guard failed\n");
		}
	}
	if (kms) {
		if (!of_machine_is_compatible("google,malibu-grizzly")) {
			dev_warn(dev, "kms is Grizzly only, skipping the DRM device\n");
		} else {
			ret = malibu_dc9x00_kms_register(dc);
			if (ret) {
				malibu_dc9x00_release_be(dc);
				return dev_err_probe(dev, ret, "KMS scaffold failed\n");
			}
		}
	}

	return 0;
}

static void malibu_dc9x00_remove(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);

	if (dc->kms_registered) {
		drm_dev_unregister(&dc->drm);
		drm_atomic_helper_shutdown(&dc->drm);
	}

	/* Raises the leaf's depth and, if the bank was sampled, clears it. */
	malibu_dc9x00_release_be(dc);
}

/*
 * drm_atomic_helper_shutdown() is only safe once drmm_mode_config_init() ran
 * in the kms path: it locks and walks the mode-config locks and lists, which
 * are still zeroed otherwise.
 */
static void malibu_dc9x00_shutdown(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);

	if (dc->kms_registered)
		drm_atomic_helper_shutdown(&dc->drm);
}

static const struct of_device_id malibu_dc9x00_of_match[] = {
	{ .compatible = "google,malibu-dc9x00" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_dc9x00_of_match);

static struct platform_driver malibu_dc9x00_driver = {
	.probe = malibu_dc9x00_probe,
	.remove = malibu_dc9x00_remove,
	.shutdown = malibu_dc9x00_shutdown,
	.driver = {
		.name = "malibu-dc9x00",
		.of_match_table = malibu_dc9x00_of_match,
	},
};
module_platform_driver(malibu_dc9x00_driver);

MODULE_DESCRIPTION("Google Malibu DC9x00 display scaffold");
MODULE_LICENSE("GPL");

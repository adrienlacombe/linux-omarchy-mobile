/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MALIBU_UFS_STAGE_H
#define _LINUX_MALIBU_UFS_STAGE_H

#include <linux/errno.h>
#include <linux/types.h>

#define MALIBU_HSIOS_PSM_STATE	0x1f
#define MALIBU_HSIOS_PSM_ON	0x10

struct malibu_ufs_psm_sample {
	u32 hsios;
	u32 hc;
	u32 phy;
	bool children_valid;
};

/* A saved observation cannot qualify a guarded release or prove a cycle. */
static inline int
malibu_cpm_ufs_check_idle_stage(const struct malibu_ufs_psm_sample *sample, bool prep_resumed)
{
	u32 expected = prep_resumed ? 0x12 : 0x13;

	if (!sample || !sample->children_valid ||
	    (sample->hsios & MALIBU_HSIOS_PSM_STATE) != MALIBU_HSIOS_PSM_ON)
		return -ENODATA;

	/* HC 0x32 is transitional even though its low bits match 0x12. */
	if (sample->phy != 0x11)
		return -EAGAIN;
	if (sample->hc == 0x32)
		return -EINPROGRESS;
	if (sample->hc != expected)
		return -EAGAIN;

	return 0;
}

#endif /* _LINUX_MALIBU_UFS_STAGE_H */

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MALIBU_SGIA_H
#define _LINUX_MALIBU_SGIA_H

/*
 * Input 4 of the inner Malibu BE level SGIA (dpu_multicast_aggr_1@f46e020),
 * named by the stock GIA map and both factory DTBs, is the DPU BE output-0
 * frame-start. The outer aggregator shares the compatible and its input 4 is
 * something else, so the number means this only on that instance.
 */
#define MALIBU_SGIA_BE_FRAME_START	4

#endif /* _LINUX_MALIBU_SGIA_H */

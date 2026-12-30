/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2023, Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef _DT_BINDINGS_CLK_QCOM_GCC_SM8635_H
#define _DT_BINDINGS_CLK_QCOM_GCC_SM8635_H

/*
 * The numbers are those of the downstream header. The gaps are clocks and
 * resets that the driver does not provide yet.
 */

/* GCC clocks */
#define GCC_GPLL0						0
#define GCC_GPLL0_OUT_EVEN					1
#define GCC_GPLL4						3
#define GCC_AGGRE_NOC_PCIE_AXI_CLK				6
#define GCC_AGGRE_UFS_PHY_AXI_CLK				7
#define GCC_AGGRE_USB3_PRIM_AXI_CLK				8
#define GCC_CAMERA_AHB_CLK					10
#define GCC_CAMERA_HF_AXI_CLK					11
#define GCC_CAMERA_HF_XO_CLK					12
#define GCC_CAMERA_SF_AXI_CLK					13
#define GCC_CAMERA_SF_XO_CLK					14
#define GCC_CFG_NOC_PCIE_ANOC_AHB_CLK				15
#define GCC_CFG_NOC_USB3_PRIM_AXI_CLK				16
#define GCC_CNOC_PCIE_SF_AXI_CLK				17
#define GCC_DDRSS_PCIE_SF_QTB_CLK				19
#define GCC_DISP_AHB_CLK					20
#define GCC_DISP_HF_AXI_CLK					21
#define GCC_DISP_XO_CLK						22
#define GCC_GPU_CFG_AHB_CLK					29
#define GCC_GPU_GPLL0_CLK_SRC					30
#define GCC_GPU_GPLL0_DIV_CLK_SRC				31
#define GCC_GPU_MEMNOC_GFX_CLK					32
#define GCC_GPU_SNOC_DVM_GFX_CLK				33
#define GCC_PCIE_0_AUX_CLK					34
#define GCC_PCIE_0_AUX_CLK_SRC					35
#define GCC_PCIE_0_CFG_AHB_CLK					36
#define GCC_PCIE_0_MSTR_AXI_CLK					37
#define GCC_PCIE_0_PHY_RCHNG_CLK				38
#define GCC_PCIE_0_PHY_RCHNG_CLK_SRC				39
#define GCC_PCIE_0_PIPE_CLK					40
#define GCC_PCIE_0_PIPE_CLK_SRC					41
#define GCC_PCIE_0_SLV_AXI_CLK					44
#define GCC_PCIE_0_SLV_Q2A_AXI_CLK				45
#define GCC_QUPV3_WRAP0_S0_CLK					65
#define GCC_QUPV3_WRAP0_S0_CLK_SRC				66
#define GCC_QUPV3_WRAP0_S3_CLK					71
#define GCC_QUPV3_WRAP0_S3_CLK_SRC				72
#define GCC_QUPV3_WRAP0_S4_CLK					73
#define GCC_QUPV3_WRAP0_S4_CLK_SRC				74
#define GCC_QUPV3_WRAP1_S0_CLK					86
#define GCC_QUPV3_WRAP1_S0_CLK_SRC				87
#define GCC_QUPV3_WRAP1_S2_CLK					90
#define GCC_QUPV3_WRAP1_S2_CLK_SRC				91
#define GCC_QUPV3_WRAP1_S3_CLK					92
#define GCC_QUPV3_WRAP1_S3_CLK_SRC				93
#define GCC_QUPV3_WRAP1_S4_CLK					94
#define GCC_QUPV3_WRAP1_S4_CLK_SRC				95
#define GCC_QUPV3_WRAP_0_M_AHB_CLK				102
#define GCC_QUPV3_WRAP_0_S_AHB_CLK				103
#define GCC_QUPV3_WRAP_1_M_AHB_CLK				106
#define GCC_QUPV3_WRAP_1_S_AHB_CLK				107
#define GCC_UFS_PHY_AHB_CLK					111
#define GCC_UFS_PHY_AXI_CLK					112
#define GCC_UFS_PHY_AXI_CLK_SRC					113
#define GCC_UFS_PHY_ICE_CORE_CLK				114
#define GCC_UFS_PHY_ICE_CORE_CLK_SRC				115
#define GCC_UFS_PHY_PHY_AUX_CLK					116
#define GCC_UFS_PHY_PHY_AUX_CLK_SRC				117
#define GCC_UFS_PHY_RX_SYMBOL_0_CLK				118
#define GCC_UFS_PHY_RX_SYMBOL_0_CLK_SRC				119
#define GCC_UFS_PHY_RX_SYMBOL_1_CLK				120
#define GCC_UFS_PHY_RX_SYMBOL_1_CLK_SRC				121
#define GCC_UFS_PHY_TX_SYMBOL_0_CLK				122
#define GCC_UFS_PHY_TX_SYMBOL_0_CLK_SRC				123
#define GCC_UFS_PHY_UNIPRO_CORE_CLK				124
#define GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC				125
#define GCC_USB30_PRIM_MASTER_CLK				126
#define GCC_USB30_PRIM_MASTER_CLK_SRC				127
#define GCC_USB30_PRIM_MOCK_UTMI_CLK				128
#define GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC			129
#define GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC		130
#define GCC_USB30_PRIM_SLEEP_CLK				131
#define GCC_USB3_PRIM_PHY_AUX_CLK				132
#define GCC_USB3_PRIM_PHY_AUX_CLK_SRC				133
#define GCC_USB3_PRIM_PHY_COM_AUX_CLK				134
#define GCC_USB3_PRIM_PHY_PIPE_CLK				135
#define GCC_USB3_PRIM_PHY_PIPE_CLK_SRC				136
#define GCC_VIDEO_AHB_CLK					137
#define GCC_VIDEO_AXI0_CLK					138
#define GCC_VIDEO_AXI1_CLK					139
#define GCC_VIDEO_XO_CLK					140

/* GCC resets */
#define GCC_PCIE_0_BCR						3
#define GCC_PCIE_0_LINK_DOWN_BCR				4
#define GCC_PCIE_0_NOCSR_COM_PHY_BCR				5
#define GCC_PCIE_0_PHY_BCR					6
#define GCC_PCIE_0_PHY_NOCSR_COM_PHY_BCR			7
#define GCC_QUSB2PHY_PRIM_BCR					15
#define GCC_UFS_PHY_BCR						18
#define GCC_USB30_PRIM_BCR					19
#define GCC_USB3_DP_PHY_PRIM_BCR				20
#define GCC_USB3_PHY_PRIM_BCR					22
#define GCC_VIDEO_AXI0_CLK_ARES					26

/* GCC power domains */
#define PCIE_0_GDSC						0
#define PCIE_0_PHY_GDSC						1
#define UFS_MEM_PHY_GDSC					2
#define UFS_PHY_GDSC						3
#define USB30_PRIM_GDSC						4
#define USB3_PHY_GDSC						5

#endif

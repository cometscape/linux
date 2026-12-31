/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 Rockchip Electronics Co., Ltd.
 *
 * Author: Michael <zixin.li@gl-inet.com>
 *
 */

#ifndef __GSV1127X_H__
#define __GSV1127X_H__

#define GSV1127X_CHIPID       0x6127
#define GSV1127X_MAILBOX_PAGE 0xFF

#define CHIPID_REGL 0x3D
#define CHIPID_REGH 0x3C

#define GSV1127X_NAME "gsv1127x"

#define STREAM_CTL_REG      0x69
#define ENABLE_STREAM		0x00
#define DISABLE_STREAM		0x20
#define MIPI_STREAMING      0x6A
#define TMDS_CLK_STATUS     0x07
#define HDMI_TX_HPD_STATUS  0x72
#define AUDIO_SAMPLE_RATE   0x40

#define HTOTAL_H	    	0x14
#define HTOTAL_L		    0x15
#define VTOTAL_H		    0x16
#define VTOTAL_L		    0x17
#define HACT_H              0x14
#define HACT_L              0x15
#define VACT_H			    0x16
#define VACT_L			    0x17
#define RX_FPS              0x18

/* What the source announces in its AVI InfoFrame */
#define RX_VIC              0x11
#define RX_COLORIMETRY      0x2E	/* 7:6 RGB range */
#define RX_COLOR_FORMAT     0x2F	/* 4:3 encoding */

#define HS_H			    0x32
#define HS_L			    0x33
#define VS_H		    	0x38
#define VS_L                0x39
#define HFP_H               0x30
#define HFP_L               0x31
#define VFP_H               0x36
#define VFP_L               0x37
#define HBP_H               0x34
#define HBP_L               0x35
#define VBP_H			    0x3A
#define VBP_L			    0x3B


#define BINVER              0x3E


#define HDMI_STATE_CONNECTED    "connected"
#define HDMI_STATE_DISCONNECTED "disconnected"


enum enum_bit {
    BIT_0 = 0,
    BIT_1,
    BIT_2,
    BIT_3,
    BIT_4,
    BIT_5,
    BIT_6,
    BIT_7
};


#endif /* __GSV1127X_H */

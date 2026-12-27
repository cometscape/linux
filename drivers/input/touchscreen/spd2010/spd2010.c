/*
 * Copyright 2021 Solomon Systech Ltd. All rights reserved.
 *
 * SSL SPD2010 Touch device driver
 *
 * Date: 2021.05.21
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/clk.h>
#include <linux/gpio.h>
#include <linux/irq.h>
//#include <linux/earlysuspend.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/input/mt.h>
#include <asm/uaccess.h>
#include <linux/of_gpio.h>
//#include <plat/gpio-cfg.h>
#include <linux/mm.h>
#include <linux/firmware.h>
#include <linux/notifier.h>
#include <linux/fb.h>
#include <linux/version.h>

#include "spd2010.h"

#ifdef TE_TIMER_ENABLE
extern void lcm_init_ex(void);
#endif 

struct i2c_client *i2c_client = NULL;


int probe_done_flag =0;
int init_startup_flag=0;
int need_lcm_reset = 0;

static char ssd_return_str[8192*2]={0};


enum _ts_work_procedure {
    TS_NO_WORK = 0,
    TS_NORMAL_WORK,
    TS_ESD_TIMER_WORK,
    TS_IN_EALRY_SUSPEND,
    TS_IN_SUSPEND,
    TS_IN_RESUME,
    TS_IN_LATE_RESUME,
    TS_IN_UPGRADE,
    TS_REMOVE_WORK,
    TS_SET_MODE,
    TS_GET_RAW_DATA,
    TS_IN_INITIALIZE,
    TS_TINT_CHK_TIMER_WORK,
    TS_TE_TIMER_WORK,
};

#if 0 //def SUPPORT_KEY_BUTTON
static int spd2010_send_key_du(struct input_dev *input, unsigned int key);
#endif 

int ssl_set_swcmd(struct i2c_client *client, int cmd);

static int ssl_report_release(struct ssl_device *);
static int ssl_init_config(struct ssl_device *ftdev);
static int ssl_init(struct ssl_device *ftdev);
static int ssl_power_control(struct ssl_device *ftdev, u8 mode);

static int ssl_hw_init(void);
static void ssl_hw_deint(void);

static inline s32 int_clear_cmd(struct i2c_client *client);
static int spd2010_startup(struct ssl_device *ftdev);
static int spd2010_quick_startup(struct ssl_device *ftdev);

static int ssl_TINT_forcebios(void);

static s32 ssl_set_mptest(struct ssl_device *ftdev, u16 value);

static int init_bios_mode(struct ssl_device *ftdev);
static int init_cpu_mode(struct ssl_device *ftdev);

int i2c_write_bios_cmd(struct i2c_client *client, u16 reg, u16 cmd);
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
int spd2010_startup_sram(struct ssl_device *ftdev,
    const u8 *fw_data, size_t data_size);

static struct delayed_work spd2010_sram_startup_work;
static struct workqueue_struct *spd2010_sram_startup_workqueue = NULL;

#else
static int ssl_boot_sequence(struct ssl_device *ftdev);
#endif


static void ssl_fw_update_controller(const struct firmware *fw, void *context);
static void ssl_rawdata_dump(char *buf);


struct _raw_ioctl {
    int	sz;
    u8	*buf;
};

struct _reg_ioctl {
    int	addr;
    int	*val;
};

struct _down_ioctl {
    int	sz;
    char *file;
};

struct _mp_ioctl {
    int mode;
    int count;
    int calldelay;
    int needback;
};

#ifdef SUPPORT_APP_MPTEST
struct _mptest_ioctl
{
int mode;
int is_lpm;
int max_limit;
int min_limit;
char test_item_name[20];
};
#endif 

#ifdef SUPPORT_GESTURE_DEMO
int m_gesture_value;
#endif	/* SUPPORT_GESTURE_DEMO */

#ifdef SUPPORT_KEY_BUTTON
static u32 m_key_map[MAX_DEVICE_KEYMAP_SIZE] = {
    KEY_BACK, KEY_MENU, KEY_HOMEPAGE, KEY_HOMEPAGE,
    KEY_BACK, KEY_BACK, KEY_BACK, KEY_BACK,
};
#endif

#define KEY_MPTEST		KEY_KPSLASH

#ifdef SUPPORT_KEY_BUTTON
static int lpm_gesture_keys[] = {
    KEY_POWER, KEY_BACK, KEY_WAKEUP, KEY_MENU, KEY_HOMEPAGE
};

#define LPM_GESTURE_KEY_CNT	(sizeof(lpm_gesture_keys) /	\
        sizeof(lpm_gesture_keys[0]))
#endif
#ifdef SUPPORT_LPM
#define POWER_STATUS_NM		0x8000
#define POWER_STATUS_LPM	0x4000
#define LPM_RESUME		(POWER_STATUS_NM | 0x0001)
#define LPM_SUSPEND		(POWER_STATUS_LPM | 0x0001)
#define LPM_SUSPEND_DELAY	(POWER_STATUS_LPM | 0x0002)

volatile int m_power_status = LPM_RESUME;	/* 0:resume , 1:suspend */

//static int ssl_read_points(struct ssl_device *ftdev,
//	struct spd2010_data *data);
#endif	/* SUPPORT_LPM */

int m_mp_total_count = -1;
int m_mp_cur_count;
int m_mp_skip_count;
int m_mp_calldealy;
int m_mp_needback;
int m_mp_status = 0;

unsigned long m_point_skip_time;

struct ssl_device *misc_dev;

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
static struct class *touchscreen_class;
#endif

u8 m_up_event[MAX_POINT_NUMBER] = {0,};

int mTotal_size;

u8 rcv_buf[9000] = {0,};
u8 tempBuf[9000] = {0,};

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
int SE_GAMMA_LL_BIOS_CMD_DONE(struct i2c_client *client)
{
    int retry_cnt = 10;
    u8 rx[4] = {0,};
    u8 rd[2] = {0,};

    rx[0] = 0x06;
    rx[1] = 0x00;
    
    i2c_master_send(client, rx, 2);
    
    while(1) {
        i2c_master_recv(client, rd, 2);
        
        if (rd[0] == 0x00 && rd[1] == 0x00)
            break;
        if (retry_cnt-- < 0) {
            ssl_err_msg("limit over, value[0x%x, 0x%x]",
                rd[0], rd[1]);
            break;
        }
    }

    return 0;
}

int ssl_write_hdp_burst(struct i2c_client *client,
        u32 add, u8 *data, u32 nByte)
{
    s32 ret;

    u8 tx[1000] = {0,};

    tx[0] = 0x40;
    tx[1] = 0x00;
    tx[2] = (nByte) & 0xff;
    tx[3] = (nByte >> 8) & 0xff;
    tx[4] = (nByte >> 16) & 0xff;
    tx[5] = (nByte >> 24) & 0xff;
    tx[6] = (add) & 0xff;
    tx[7] = (add >> 8) & 0xff;
    tx[8] = (add >> 16) & 0xff;
    tx[9] = (add >> 24) & 0xff;
    memcpy((u8 *)&tx[10], data, nByte);

//   ssl_dbg_msg("address[0x%x] lenght [%d]", add, nByte );

    ret = i2c_master_send(client, tx, nByte + 10);

    return ret;
}

int SE_GAMMA_LL_WRITE_IC_BURST_BIOS(struct i2c_client *client,
        u32 add, u8 *data, u32 nByte)
{
    s32 ret = 0;
s8 retry_cnt = 5;


write_retry:

//ssl_dbg_msg("write hdp burst address[0x%x] lenght [%d] retrycnt[%d]", add, nByte,retry_cnt );
ret = ssl_write_hdp_burst(client, add, data, nByte);

if(ret<0 && retry_cnt>0)
{
    mdelay(1);
    retry_cnt--;
    ssl_err_msg("write hdp burst error!!! address[0x%x] lenght [%d] retrycnt[%d]", add, nByte,retry_cnt );
    goto write_retry;
}
    udelay(20);
retry_cnt =3;

    /* Write BIOS CMD */
    ret = i2c_write_bios_cmd(client, 0x0006, 0x0030);
if(ret<0 && retry_cnt>0)
{
    mdelay(1);
    retry_cnt--;
    ssl_err_msg("write bios cmd error!!!, retrycnt[%d]", retry_cnt);
    goto write_retry;
}
if(ret>=0) ret = 0;
    return ret;
}

s32 ssl_i2c_read_burst(struct i2c_client *client,
        u8 *rx, u32 n_rx)
{
    s32 ret;
    u8 rtx[2] = {0,};

    rtx[0] = 0x40;
    rtx[1] = 0x00;

    ret = i2c_master_send(client, (u8 *)&rtx, sizeof(rtx));
    if (ret < 0) {
        ssl_err_msg("I2C READ CMD FAIL (%d)", ret);
        return ret;
    }
    
    udelay(15);

    ret = i2c_master_recv(client, rx, n_rx);
    if (ret < 0) {
        ssl_err_msg("I2C READ DATA FAIL (%d) (0x%p)",
            ret, (void *)rx);
        return ret;
    }
    
    udelay(60);

    return ret;
}

int SE_GAMMA_LL_READ_IC_BURST_BIOS(struct i2c_client *client,
    u32 add, u8 *rdata, u32 rnByte)
{
    s32 ret=0;
s8 retry_cnt = 5;
    u8 tx[10] = {0,};

    /* Write HDP */
    tx[0] = 0x40;
    tx[1] = 0x00;
    tx[2] = (rnByte) & 0xff;
    tx[3] = (rnByte >> 8) & 0xff;
    tx[4] = (rnByte >> 16) & 0xff;
    tx[5] = (rnByte >> 24) & 0xff;
    tx[6] = (add) & 0xff;
    tx[7] = (add >> 8) & 0xff;
    tx[8] = (add >> 16) & 0xff;
    tx[9] = (add >> 24) & 0xff;

//read_retry:
    ret = i2c_master_send(client, tx, sizeof(tx));

if(ret<0 && retry_cnt>0)
{
    mdelay(1);
    retry_cnt--;
    ssl_dbg_msg("write hdp cmd error before hdp read!!! address[0x%x] lenght [%d] retrycnt[%d]", add, rnByte,retry_cnt );
//     goto read_retry;
}

    udelay(15);

    /* Write BIOS CMD */
    i2c_write_bios_cmd(client, 0x0006, 0x0031);

    udelay(15);

    SE_GAMMA_LL_BIOS_CMD_DONE(client);

    udelay(15);
retry_cnt =3;

    /* Read HDP */
    ret = ssl_i2c_read_burst(client, rdata, rnByte);
if(ret<0 && retry_cnt>0)
{
    mdelay(1);
    retry_cnt--;
    ssl_dbg_msg("read hdp burst error!!! address[0x%x] lenght [%d] retrycnt[%d]", add, rnByte,retry_cnt );
//    goto read_retry;
}
if(ret>=0) ret = 0;
    return ret;
}
#endif

static inline s32 ssl_get_version(struct i2c_client *client,
    struct ssl_version *version)
{
    int err = 0;
    u8 temp[20] = {0};

    /*
    * Version field infomation
    * 1 - 4  : dummy
    * 5 - 6  : Display version
    * 7 - 10 : PID (ASCII)
    * 11 - 18: IC Name (ASCII)
    * 19 - 20: Hidden version
    */

    if (client == NULL) {
        ssl_dbg_msg("client is NULL");
        return -EAGAIN;
    }

    err = ts_read_data(client,
        SPD2010_DISPLAY_VERSION, (u8 *)(temp), 20);

    if (err < 0) {
        ssl_dbg_msg("error : read version fail!!!");
        return -EAGAIN;
    }

    /* apply to version struct */
    version->display_version = temp[4] | (temp[5] << 8);
    version->productID01 = temp[6] | (temp[7] << 8) |
                    (temp[8] << 16) | (temp[9] << 24);
    version->productID02 = 0xffffffff;
    version->ICName02 = temp[10] | (temp[11] << 8) |
                    (temp[12] << 16) | (temp[13] << 24);
    version->ICName01 = temp[14] | (temp[15] << 8) |
                    (temp[16] << 16) | (temp[17] << 24);
    version->hidden_version = temp[18] | (temp[19] << 8);

    ssl_dbg_msg("Display version [%d]", version->display_version );
    ssl_dbg_msg("Hidden version [%d]", version->hidden_version );

if(version->display_version > 0) 
    return version->display_version;
else
    return 0;
}

/* Point Info status check function */
static int SNL_Read(struct i2c_client *client,
    u8 *snl_val)
{
    int err = 0;
    int retry_cnt = 2;
    u8 SNL_buf[4] = {0};

    memset(SNL_buf, 0, 4);

snl_retry:
    err = ts_read_data(client, SPD2010_GET_STATUS,
        (u8 *)(SNL_buf), 4);

    if (err < 0) {
        ssl_dbg_msg("SnL read fail");
        if (retry_cnt-- > 0) {
            udelay(5);
            goto snl_retry;
        } else {
            return err;
        }
    } else {
        snl_val[0] = SNL_buf[0];
        snl_val[1] = SNL_buf[1];
        snl_val[2] = SNL_buf[2];
        snl_val[3] = SNL_buf[3];
    }

    return err;
}

#ifdef SUPPORT_ESD_CHECKSUM

static int SNL_Read_with_CHKSUM(struct i2c_client *client,
    u8 *snl_val, u8 *chksum_val)
{
    int err = 0;
    int retry_cnt = 2;
    u8 SNL_buf[6] = {0};

    memset(SNL_buf, 0, 6);

snl_retry:
    err = ts_read_data(client, SPD2010_GET_STATUS,
        (u8 *)(SNL_buf), 6);

    if (err < 0) {
        ssl_dbg_msg("SnL read fail");
        if (retry_cnt-- > 0) {
            udelay(5);
            goto snl_retry;
        } else {
            return err;
        }
    } else {
        snl_val[0] = SNL_buf[0];
        snl_val[1] = SNL_buf[1];
        snl_val[2] = SNL_buf[2];
        snl_val[3] = SNL_buf[3];
        chksum_val[0] = SNL_buf[4];
        chksum_val[1] = SNL_buf[5];
    }

    return err;
}
#endif 

/* HDP status check function */
static int HDP_Done_Check(struct i2c_client *client,
    int *nByte, int *status)
{
    int err = 0;
    int retry_cnt = 2;
    u8 HDP_Status[8] = {0};

    memset(HDP_Status, 0, 8);

hdp_retry:
    err = ts_read_data(client,
        SPD2010_CHECK_HDP, (u8 *)(HDP_Status), 8);

    if (err < 0) {
        ssl_dbg_msg("error : read HDP Status");
        if (retry_cnt-- > 0) {
            udelay(5);
            goto hdp_retry;
        } else {
            return err;
        }
    } else {
        /* Next Packet Length */
        *nByte = HDP_Status[2] | (HDP_Status[3] << 8);
        /* Status */
        *status = HDP_Status[5];
    }
    return err;
}

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
static int spd2010_cpu_run(void)
{
    int err = 0;
    u16 val = TOUCH_POINT_MODE;
    u16 cmd = TOUCH_START_CMD;
    u8 rd_val[2] = {0,};
    u8 TIC_Status[4] = {0xff, 0xff, 0xff, 0xff};

    err = ts_read_data(misc_dev->client,
        SPD2010_GET_STATUS, TIC_Status, 4);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    } else {
        ssl_dbg_msg("read SnL value : (0x%x, 0x%x)",
            TIC_Status[0], TIC_Status[1]);
    }

    /*
    * 4bit : TINT Low
    * 5bit : TIC_IN_CPU
    * 6bit : TIC_IN_BIOS
    * 7bit : TIC_BUSY
    */
    if (((TIC_Status[1] >> 4) & 1) == 1) {
        if (((TIC_Status[1] >> 5) & 1) == 1) {
            /* Touch mode set to 0 */
            ts_write_data(misc_dev->client,
                SPD2010_TOUCH_MODE, (u8 *)&(val), 2);

            msleep(2);

            /* Touch mode recheck */
            ts_read_data(misc_dev->client,
                SPD2010_TOUCH_MODE, rd_val, 2);
            if (rd_val[0] == 0x00 && rd_val[1] == 0x00)
                ssl_dbg_msg("Set to Point draw mode");
            else
                return -1;

            msleep(2);

            /* Touch start command send */
            ssl_dbg_msg("Touch start command send");
            ts_write_data(misc_dev->client,
                SPD2010_TOUCH_START, (u8 *)&(cmd), 2);

            msleep(2);

            /* Clear Int */
            int_clear_cmd(misc_dev->client);
        }
    }

    return err;
}
#endif

/* rawdata queue process */
static char *get_rear_queue_buff(struct spd2010_data *ftdata)
{
    char *ptr = NULL;

    if ((ftdata->queue_rear + 1) % SPD2010_MAX_RAWDATA_QUEUE ==
            ftdata->queue_front)
{  
    ssl_dbg_msg("queue buffer is full");
        return NULL;
}
    ptr = (char *)&(ftdata->rawData[(ftdata->queue_rear + 1) %
            SPD2010_MAX_RAWDATA_QUEUE][0]);
    return ptr;
}

static int put_queue(struct spd2010_data *ftdata)
{
    if ((ftdata->queue_rear + 1) % SPD2010_MAX_RAWDATA_QUEUE ==
            ftdata->queue_front)
        return -1;

    ftdata->queue_rear = (ftdata->queue_rear + 1) %
        SPD2010_MAX_RAWDATA_QUEUE;

    return 0;
}

static u8 *get_front_queue_buff(struct spd2010_data *ftdata)
{
    int tmp = ftdata->queue_front;

    if (ftdata->queue_front == ftdata->queue_rear)
        return NULL;

    tmp = (ftdata->queue_front + 1) % SPD2010_MAX_RAWDATA_QUEUE;

    return (u8 *)&(ftdata->rawData[tmp][0]);
}

static int get_queue(struct spd2010_data *ftdata)
{
    if (ftdata->queue_front == ftdata->queue_rear)
        return -1;

    ftdata->queue_front = (ftdata->queue_front + 1) %
        SPD2010_MAX_RAWDATA_QUEUE;

    return 0;
}

/**************************************************************************/
// irq Interface
/**************************************************************************/
/**
 * ts_enable_irq - enable irq function.
 *
 */
void ts_enable_irq(void)
{
    enable_irq(misc_dev->irq);
ssl_dbg_msg("enable IRQ ----");
}

/**
 * ts_irq_disable - disable irq function.
 *
 */
void ts_disable_irq(void)
{
    disable_irq(misc_dev->irq);
ssl_dbg_msg("disable IRQ ----");
}

#ifdef SUPPORT_ESD_CHECKSUM
/* It calculate the checksum for ESD */
static int esd_checksum(u8 *data, int st_idx, int length,
    u8 *xor, u8 *sum)
{
    int ret = -1;
    int i = 0;

    if (data == NULL) {
        ssl_dbg_msg("data is null!!!");
        goto out;
    }

    if (length < 1) {
        ssl_dbg_msg("length(%d) is smaller than 1!!", length);
        goto out;
    }

    if (xor == NULL || sum == NULL) {
        ssl_dbg_msg(" xor or sum is null!!");
        goto out;
    }

    *xor = 0;
    *sum = 0;

    for (i = st_idx; i < length; i++) {
        *xor ^= data[i];
        *sum += data[i];
    }

    ret = 0;
out:
    return ret;
}
#endif	/* SUPPORT_ESD_CHECKSUM */

/* I2C read function. */
int ts_read_data(struct i2c_client *client, u16 reg, u8 *values, u16 length)
{
    s32 ret;

    /* select register*/
    ret = i2c_master_send(client, (u8 *)&reg, 2);
    if (ret < 0) {
        ssl_warn_msg("I2C READ CMD FAIL");
        return ret;
    }

    /* for setup tx transaction. */
    udelay(DELAY_FOR_TRANSCATION);
    ret = i2c_master_recv(client, values, length);

    if (ret < 0) {
        ssl_warn_msg("I2C READ DATA FAIL (%d) (0x%04X)", ret, reg);
        return ret;
    }

    udelay(DELAY_FOR_POST_TRANSCATION);

    return length;
}


/*
* values : Buffer to store data
* total_cnt : Size of data to be stored
* length : Full frame length
*/

int ts_read_data_raw(struct ssl_device *ftdev,
    struct spd2010_data *data, u16 reg,
    u8 *values, int *total_cnt, u16 length)
{
    int i = 0;
    int final_flag = 0;
    s32 ret = 0;

    memset(rcv_buf, 0, 9000);

    /* HDP status read */
    ret = i2c_master_send(ftdev->client, (u8 *)&reg, 2);
    if (ret < 0) {
        ssl_dbg_msg("I2C READ CMD FAIL");
        return ret;
    }

    ret = i2c_master_recv(ftdev->client, rcv_buf, length);
    if (ret < 0) {
        ssl_dbg_msg("I2C READ DATA FAIL (%d) (0x%04X)",
            ret, reg);
        return ret;
    }

    /* Data Info */
    data->data_info = rcv_buf[DATA_INFO_LOC];
    if (((rcv_buf[DATA_INFO_LOC] >> 6) & 0x01) == 1)
        final_flag = 1;

    ftdev->ftconfig->total_size =
        rcv_buf[FULL_BYTE_LOW] | (rcv_buf[FULL_BYTE_HIGH] << 8);

    for (i = 0 ; i < length; i++)
        values[i] = rcv_buf[i];

    udelay(20);

    if (ftdev->ftconfig->total_size ==
        length - (FULL_HEADER_LOC + FULL_HEADER_SIZE)) {
        mTotal_size = ftdev->ftconfig->total_size+ ALL_HEADER_SIZE;

        if (final_flag == 1)
            return 1;
        else
            return ret;
    } else {
        ssl_dbg_msg("Error - total size : %d, full packet size : %d",
            ftdev->ftconfig->total_size, length);
        return ret;
    }
}



/* I2C read function. It support several byte for the write. */
int ts_read_data_ex(struct i2c_client *client, u8 *reg, u16 regLen,
        u8 *values, u16 length)
{
    s32 ret;

    /* select register */
    ret = i2c_master_send(client, reg, regLen);
    if (ret < 0) {
        ssl_warn_msg("I2C READ CMD FAIL");
        return ret;
    }

    /* for setup tx transaction. */
    udelay(DELAY_FOR_TRANSCATION);
    ret = i2c_master_recv(client, values, length);

    if (ret < 0) {
        ssl_warn_msg("I2C READ DATA FAIL (%d)", ret);
        return ret;
    }

    udelay(10);	/*DELAY_FOR_POST_TRANSCATION*/

    return length;
}
/* I2C write function. */
int ts_write_data(struct i2c_client *client, u16 reg, u8 *values, u16 length)
{
    s32 ret;
    s32 retry = 2;
    u8 pkt[64];				/* max packet */

    memset(pkt, 0, 64);

    pkt[0] = (reg)&0xff;			/* reg addr */
    pkt[1] = (reg >> 8)&0xff;
    memcpy((u8 *)&pkt[2], values, length);

again:
    ret = i2c_master_send(client, pkt, length + 2);
    if (ret < 0) {
        ssl_warn_msg("I2C WRITE FAIL : 0x%x", reg);
        if ((retry--) > 0)
            goto again;

        return ret;
    }

    udelay(DELAY_FOR_POST_TRANSCATION);

    return length;
}

void ts_write_data_burst(struct i2c_client *client,
    u16 reg, u8 *values, u16 length)
{
    s32 ret;
    s32 retry = 2;
    u8 pkt[520]; /* max packet */

    memset(pkt, 0, 520);

    pkt[0] = (reg)&0xff;	/* reg addr */
    pkt[1] = (reg >> 8)&0xff;
    memcpy((u8 *)&pkt[2], values, length);

again:
    ret = i2c_master_send(client, pkt, length + 2);
    if (ret < 0) {
        ssl_dbg_msg("I2C WRITE FAIL : 0x%x / 0x%x",
            reg, pkt[2]);
        if ((retry--) > 0)
            goto again;

    }
}

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
int i2c_write_bios_cmd(struct i2c_client *client,
        u16 reg, u16 cmd)
{
    s32 ret;
    u8 tx[4] = {0,};

    tx[0] = (reg) & 0xff;
    tx[1] = (reg >> 8) & 0xff;
    tx[2] = (cmd) & 0xff;
    tx[3] = (cmd >> 8) & 0xff;

    ret = i2c_master_send(client, tx, sizeof(tx));

    if (ret < 0)
        ssl_err_msg("I2C cmd fail --reg:[ 0x%x], cmd: [0x%x]", reg, cmd);
return ret;
}

int SE_GAMMA_LL_WRITE_IC_REG_BIOS(struct i2c_client *client,
        u32 add, u32 wd)
{
    s32 ret = 0;
    u8 tx[10] = {0,};

    /* Write HDP */
    tx[0] = 0x40;
    tx[1] = 0x00;
    tx[2] = (add) & 0xff;
    tx[3] = (add >> 8) & 0xff;
    tx[4] = (add >> 16) & 0xff;
    tx[5] = (add >> 24) & 0xff;
    tx[6] = (wd) & 0xff;
    tx[7] = (wd >> 8) & 0xff;
    tx[8] = (wd >> 16) & 0xff;
    tx[9] = (wd >> 24) & 0xff;

    i2c_master_send(client, tx, sizeof(tx));

    udelay(15);

    /* Write BIOS CMD */
    i2c_write_bios_cmd(client, 0x0006, 0x0010);

    return ret;
}
#endif

#ifdef SUPPORT_TMC_I2C_LENGTH
static inline s32 ts_read_tmc_i2c(struct i2c_client *client, u16 *i2c_len)
{
    int err = 0;

    err = ts_read_data(client, SPD2010_TMC_I2C_LENGTH, (u8 *)(i2c_len), 2);

    if (err < 0) {
        ssl_warn_msg("error : read TMC I2C Length");
        return -EAGAIN;
    }

    ssl_dbg_msg("read TMC I2C Length : 0x%04x", *i2c_len);
    return err;
}

static inline s32 ts_write_tmc_i2c(struct i2c_client *client, u16 i2c_len)
{
    int err = 0;

    err = ts_write_data(client, SPD2010_TMC_I2C_LENGTH,
            (u8 *)(&i2c_len), 2);

    if (err < 0) {
        ssl_warn_msg("error : write TMC I2C Length");
        return -EAGAIN;
    }

    return err;
}
#endif	/* SUPPORT_TMC_I2C_LENGTH */

/* get gesture */
static inline s32 ts_read_gesture(struct i2c_client *client,
        u16 *gesture, u16 length)
{
    int err = 0;

    err = ts_read_data(client,
            SPD2010_GET_GESTURE, (u8 *)(gesture), length);

    if (err < 0) {
        ssl_warn_msg("error : read Gesture");
        return -EAGAIN;
    }

    ssl_dbg_msg("read gesture : 0x%04x", *gesture);
    return err;
}

/* get key touch */
static inline s32 ts_read_keydata(struct i2c_client *client, u8 *keydata)
{
    int err = 0;

    err = ts_read_data(client, SPD2010_GET_KEYDATA, (u8 *)(keydata), 2);

    if (err < 0) {
        ssl_warn_msg("error : read key data");
        return -EAGAIN;
    }

    ssl_dbg_msg("read key data : 0x%02x%02x", keydata[1], keydata[0]);

    return err;
}


int ssl_gesture_init(struct ssl_device *ftdev)
{
#ifdef KEY_GESTURE_UP 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_UP); 
#endif	/* KEY_GESTURE_UP */

#ifdef KEY_GESTURE_DOWN 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_DOWN); 
#endif	/* KEY_GESTURE_DOWN */

#ifdef KEY_GESTURE_LEFT 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_LEFT); 
#endif	/* KEY_GESTURE_LEFT */

#ifdef KEY_GESTURE_RIGHT 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_RIGHT); 
#endif	/* KEY_GESTURE_RIGHT */

#ifdef KEY_GESTURE_DOUBLECLICK 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_DOUBLECLICK); 
input_set_capability(ftdev->input_dev, EV_KEY, KEY_POWER); 
#endif	/* KEY_GESTURE_DOUBLECLICK */

#ifdef KEY_GESTURE_O 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_O); 
#endif	/* KEY_GESTURE_O */

#ifdef KEY_GESTURE_W 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_W); 
#endif	/* KEY_GESTURE_W */

#ifdef KEY_GESTURE_M 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_M); 
#endif	/* KEY_GESTURE_M */

#ifdef KEY_GESTURE_E 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_E); 
#endif	/* KEY_GESTURE_E */

#ifdef KEY_GESTURE_S 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_S); 
#endif	/* KEY_GESTURE_S */

#ifdef KEY_GESTURE_Z 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_Z); 
#endif	/* KEY_GESTURE_Z */

#ifdef KEY_GESTURE_C 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_C); 
#endif	/* KEY_GESTURE_C */

#ifdef KEY_GESTURE_U 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_U); 
#endif	/* KEY_GESTURE_U */

#ifdef KEY_GESTURE_U_DOWN 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_U_DOWN); 
#endif	/* KEY_GESTURE_U_DOWN */

#ifdef KEY_GESTURE_U_RIGHT 
    input_set_capability(ftdev->input_dev, EV_KEY, KEY_GESTURE_U_RIGHT); 
#endif	/* KEY_GESTURE_U_RIGHT */

    return 0;
}

void ssl_gesture_report(struct ssl_device *ftdev, int gesture_code)
{  
    ssl_warn_msg("---> gesture_code = 0x%x", gesture_code);

    switch(gesture_code)
    {
#ifdef KEY_GESTURE_UP 
        case GESTURE_UP:
            input_report_key(ftdev->input_dev, KEY_GESTURE_UP, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_UP, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_UP");
            break;
#endif	/* KEY_GESTURE_UP */
#ifdef KEY_GESTURE_DOWN 
        case GESTURE_DOWN:
            input_report_key(ftdev->input_dev, KEY_GESTURE_DOWN, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_DOWN, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_DOWN");
            break;
#endif	/* KEY_GESTURE_DOWN */
#ifdef KEY_GESTURE_LEFT 
        case GESTURE_LEFT:
            input_report_key(ftdev->input_dev, KEY_GESTURE_LEFT, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_LEFT, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_LEFT");
            break;
#endif	/* KEY_GESTURE_LEFT */
#ifdef KEY_GESTURE_RIGHT 
        case GESTURE_RIGHT:
            input_report_key(ftdev->input_dev, KEY_GESTURE_RIGHT, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_RIGHT, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_RIGHT");
            break;
#endif	/* KEY_GESTURE_RIGHT */
#ifdef KEY_GESTURE_DOUBLECLICK 
        case GESTURE_DOUBLECLICK:
            input_report_key(ftdev->input_dev, KEY_GESTURE_DOUBLECLICK, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_DOUBLECLICK, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_DOUBLECLICK");
            break;
#endif	/* KEY_GESTURE_DOUBLECLICK */
#ifdef KEY_GESTURE_O 
        case GESTURE_O:
            input_report_key(ftdev->input_dev, KEY_GESTURE_O, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_O, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_O");
            break;
#endif	/* KEY_GESTURE_O */
#ifdef KEY_GESTURE_W 
        case GESTURE_W:
            input_report_key(ftdev->input_dev, KEY_GESTURE_W, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_W, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_W");
            break;
#endif	/* KEY_GESTURE_W */
#ifdef KEY_GESTURE_M 
        case GESTURE_M:
            input_report_key(ftdev->input_dev, KEY_GESTURE_M, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_M, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_M");
            break;
#endif	/* KEY_GESTURE_M */
#ifdef KEY_GESTURE_E 
        case GESTURE_E:
            input_report_key(ftdev->input_dev, KEY_GESTURE_E, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_E, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_E");
            break;
#endif	/* KEY_GESTURE_E */
#ifdef KEY_GESTURE_S 
        case GESTURE_S:
            input_report_key(ftdev->input_dev, KEY_GESTURE_S, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_S, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_S");
            break;
#endif	/* KEY_GESTURE_S */
#ifdef KEY_GESTURE_Z 
        case GESTURE_Z:
            input_report_key(ftdev->input_dev, KEY_GESTURE_Z, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_Z, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_Z");
            break;
#endif	/* KEY_GESTURE_Z */
#ifdef KEY_GESTURE_C 
        case GESTURE_C:
            input_report_key(ftdev->input_dev, KEY_GESTURE_C, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_C, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_C");
            break;
#endif	/* KEY_GESTURE_C */
#ifdef KEY_GESTURE_U 
        case GESTURE_U:
            input_report_key(ftdev->input_dev, KEY_GESTURE_U, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_U, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_U");
            break;
#endif	/* KEY_GESTURE_U */
#ifdef KEY_GESTURE_U_DOWN 
        case GESTURE_U_DOWN:
            input_report_key(ftdev->input_dev, KEY_GESTURE_U_DOWN, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_U_DOWN, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_U_DOWN");
            break;
#endif	/* KEY_GESTURE_U_DOWN */
#ifdef KEY_GESTURE_U_RIGHT 
        case GESTURE_U_RIGHT:
            input_report_key(ftdev->input_dev, KEY_GESTURE_U_RIGHT, 1);
            input_sync(ftdev->input_dev);
            input_report_key(ftdev->input_dev, KEY_GESTURE_U_RIGHT, 0);
            input_sync(ftdev->input_dev);
            ssl_warn_msg("---> reporting KEY_GESTURE_U_RIGHT");
            break;
#endif	/* KEY_GESTURE_U_RIGHT */
        default:
            break;
    }
}

void ssl_gesture_check(int gesture_code)
{
    ssl_dbg_msg("---> gesture_code = 0x%x",
        gesture_code);

    switch (gesture_code) {
    case GESTURE_UP:
        ssl_dbg_msg("KEY_GESTURE_UP");
        break;
    case GESTURE_DOWN:
        ssl_dbg_msg("KEY_GESTURE_DOWN");
        break;
    case GESTURE_LEFT:
        ssl_dbg_msg("KEY_GESTURE_LEFT");
        break;
    case GESTURE_RIGHT:
        ssl_dbg_msg("KEY_GESTURE_RIGHT");
        break;
    case GESTURE_DOUBLECLICK:
        ssl_dbg_msg(
        "KEY_GESTURE_KNOCK-ON");
    input_report_key(misc_dev->input_dev, KEY_POWER, 1);
    input_sync(misc_dev->input_dev);
    input_report_key(misc_dev->input_dev, KEY_POWER, 0);
    input_sync(misc_dev->input_dev);
    
        break;
    case GESTURE_O:
        ssl_dbg_msg("KEY_GESTURE_O");
        break;
    case GESTURE_W:
        ssl_dbg_msg("KEY_GESTURE_W");
        break;
    case GESTURE_M:
        ssl_dbg_msg("KEY_GESTURE_M");
        break;
    case GESTURE_E:
        ssl_dbg_msg("KEY_GESTURE_E");
        break;
    case GESTURE_S:
        ssl_dbg_msg("KEY_GESTURE_S");
        break;
    case GESTURE_Z:
        ssl_dbg_msg("KEY_GESTURE_Z");
        break;
    case GESTURE_C:
        ssl_dbg_msg("KEY_GESTURE_C");
        break;
    case GESTURE_U:
        ssl_dbg_msg("KEY_GESTURE_U");
        break;
    case GESTURE_U_DOWN:
        ssl_dbg_msg("KEY_GESTURE_U_DOWN");
        break;
    case GESTURE_U_RIGHT:
        ssl_dbg_msg("KEY_GESTURE_U_RIGHT");
        break;
    default:
        break;
    }
}

#ifdef TE_TIMER_ENABLE
static void te_checktime_init(struct ssl_device *ftdev)
{
    ftdev->te_check_time = jiffies;
}

static void te_timeout_handler(unsigned long data)
{
    struct ssl_device *ftdev = (struct ssl_device *)data;

    if (ftdev == NULL)
        return;

    ftdev->p_te_tmr = NULL;
    queue_work(ftdev->te_tmr_workqueue, &ftdev->te_tmr_work);
}

static void te_timer_start(u16 sec, struct ssl_device *ftdev)
{
    if (ftdev == NULL)
        return;

    if (ftdev->p_te_tmr != NULL)
        timer_delete(ftdev->p_te_tmr);

    ftdev->p_te_tmr = NULL;

    init_timer(&(ftdev->te_tmr));
    ftdev->te_tmr.data = (unsigned long)(ftdev);
    ftdev->te_tmr.function = te_timeout_handler;
    ftdev->te_tmr.expires = jiffies + HZ*sec;
    ftdev->p_te_tmr = &ftdev->te_tmr;
    add_timer(&ftdev->te_tmr);
}

static void te_timer_stop(struct ssl_device *ftdev)
{
    if (ftdev == NULL)
        return;

    if (ftdev->p_te_tmr)
        timer_delete(ftdev->p_te_tmr);

    ftdev->p_te_tmr = NULL;
}

static void touch_te_tmr_work(struct work_struct *work)
{
struct ssl_device *ftdev = 
    container_of(work, struct ssl_device, te_tmr_work);

ssl_dbg_msg("te tmr queue work ++");
if (ftdev == NULL) {
    ssl_err_msg("touch dev == NULL ?");
    goto fail_timer_out_init;
}
#ifdef SUPPORT_LPM
if( m_power_status != LPM_RESUME)
{
    ssl_err_msg("TE timer check: not in LPM_RESUME mode");
    goto fail_timer_out_init;
}
#endif 
if((jiffies - ftdev->te_check_time) > HZ * SPD2010_CHECK_TE_TIMER) {
    ssl_err_msg("TE TIMER(%d) %lu - %lu = %lu", HZ, jiffies,
            ftdev->te_check_time, jiffies-ftdev->te_check_time);
    ssl_err_msg("TE timeout recovery");
    ts_disable_irq();
    ftdev->work_procedure = TS_TE_TIMER_WORK;
    lcm_init_ex();
    ssl_report_release(ftdev);
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
    spd2010_fw_run_in_sram(ftdev);
#else      
    ssl_power_control(ftdev, POWER_RESET);
    spd2010_startup(ftdev);
#endif
    ftdev->work_procedure = TS_NO_WORK;
    ts_enable_irq();
}
fail_timer_out_init:
te_timer_start(SPD2010_CHECK_TE_TIMER, ftdev);
}

#endif 

/* ESD TIMER */
#if ESD_TIMER_ENABLE
static void esd_checktime_init(struct ssl_device *ftdev)
{
    ftdev->esd_check_time = jiffies;
}

static void esd_timeout_handler(unsigned long data)
{
    struct ssl_device *ftdev = (struct ssl_device *)data;

    if (ftdev == NULL)
        return;

    ftdev->p_esd_tmr = NULL;
    queue_work(ftdev->tmr_workqueue, &ftdev->tmr_work);
}

static void esd_timer_start(u16 sec, struct ssl_device *ftdev)
{
    if (ftdev == NULL)
        return;

    if (ftdev->p_esd_tmr != NULL)
        timer_delete(ftdev->p_esd_tmr);

    ftdev->p_esd_tmr = NULL;

    init_timer(&(ftdev->esd_tmr));
    ftdev->esd_tmr.data = (unsigned long)(ftdev);
    ftdev->esd_tmr.function = esd_timeout_handler;
    ftdev->esd_tmr.expires = jiffies + HZ*sec;
    ftdev->p_esd_tmr = &ftdev->esd_tmr;
    add_timer(&ftdev->esd_tmr);
}

static void esd_timer_stop(struct ssl_device *ftdev)
{
    if (ftdev == NULL)
        return;

    if (ftdev->p_esd_tmr)
        timer_delete(ftdev->p_esd_tmr);

    ftdev->p_esd_tmr = NULL;
}

static void touch_esd_tmr_work(struct work_struct *work)
{
    struct ssl_device *ftdev =
        container_of(work, struct ssl_device, tmr_work);

    ssl_dbg_msg("tmr queue work ++");
    if (ftdev == NULL) {
        ssl_warn_msg("touch dev == NULL ?");
        goto fail_time_out_init;
    }

#ifdef SUPPORT_APP_MPTEST
if(ftdev->mptest_mode != MPTEST_STOP)
{
    ssl_warn_msg("MPtest[0x%x] ongoing ", ftdev->mptest_mode);
    return;
}
#endif 

    if (down_trylock(&ftdev->work_procedure_lock)) {
        ssl_warn_msg("fail to occupy sema");
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
        return;
    }

    if (ftdev->work_procedure != TS_NO_WORK) {
        ssl_warn_msg("other process occupied (%d)",
                ftdev->work_procedure);
        up(&ftdev->work_procedure_lock);
        return;
    }

    ts_disable_irq();
    ftdev->work_procedure = TS_ESD_TIMER_WORK;

    ssl_warn_msg("ESD TIMER(%d) %lu - %lu = %lu", HZ, jiffies,
            ftdev->esd_check_time, jiffies-ftdev->esd_check_time);

    if ((jiffies - ftdev->esd_check_time) > HZ * SPD2010_CHECK_ESD_TIMER) {
        ssl_err_msg("ESD timeout recovery");

        ssl_report_release(ftdev);
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
    spd2010_fw_run_in_sram(ftdev);
#else      
    ssl_power_control(ftdev, POWER_RESET);
    spd2010_quick_startup(ftdev);
#endif
        /* spd2010_reset(); */
    }

    ftdev->work_procedure = TS_NO_WORK;

    up(&ftdev->work_procedure_lock);
    ssl_dbg_msg("tmr queue work ----");

    esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
    ts_enable_irq();

    return;

fail_time_out_init:
    ssl_dbg_msg("tmr work : restart error");
    ftdev->work_procedure = TS_NO_WORK;
    up(&ftdev->work_procedure_lock);
    esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
    ts_enable_irq();
}
#endif	/* ESD_TIMER_ENABLE */

static void tint_checktime_init(struct ssl_device *ftdev)
{
    ftdev->abnormal_check_time = jiffies;
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
static void tint_chk_timeout_handler(unsigned long data)
{
    struct ssl_device *ftdev = (struct ssl_device *)data;
#else
static void tint_chk_timeout_handler(struct timer_list *t)
{
struct ssl_device *ftdev = timer_container_of(ftdev, t, tint_chk_tmr);
#endif
    if (ftdev == NULL)
        return;

    ftdev->p_tint_chk_tmr = NULL;
    queue_work(ftdev->tint_check_tmr_workqueue,
            &ftdev->tint_check_tmr_work);
}

static void tint_check_timer_start(u16 sec,
                struct ssl_device *ftdev)
{
    if (ftdev == NULL)
        return;

    if (ftdev->p_tint_chk_tmr != NULL)
        timer_delete(ftdev->p_tint_chk_tmr);

    ftdev->p_tint_chk_tmr = NULL;

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
    init_timer(&(ftdev->tint_chk_tmr));
    ftdev->tint_chk_tmr.data = (unsigned long)(ftdev);
    ftdev->tint_chk_tmr.function = tint_chk_timeout_handler;
    ftdev->tint_chk_tmr.expires = jiffies + (HZ * sec);
    ftdev->p_tint_chk_tmr = &ftdev->tint_chk_tmr;
    add_timer(&ftdev->tint_chk_tmr);
#else
    timer_setup(&(ftdev->tint_chk_tmr), tint_chk_timeout_handler, 0);
#endif
}

static void tint_chk_timer_stop(struct ssl_device *ftdev)
{
    if (ftdev == NULL) {
        ssl_dbg_msg("ssl_device is NULL");
        return;
    }

    if (ftdev->p_tint_chk_tmr) {
        ssl_dbg_msg("call timer_delete( )");
        timer_delete(ftdev->p_tint_chk_tmr);
    }

    ftdev->p_tint_chk_tmr = NULL;
}

static void tint_check_tmr_work(struct work_struct *work)
{
    struct ssl_device *ftdev =
        container_of(work, struct ssl_device, tint_check_tmr_work);

    ssl_info_msg("=== tint check tmr queue work ++");
    if (ftdev == NULL) {
        ssl_dbg_msg("touch dev == NULL ?");
        /*goto fail_chksum_time_out_init;*/
        goto out_init;
    }

    if (down_trylock(&ftdev->work_procedure_lock)) {
        ssl_dbg_msg("fail to occupy sema");
        tint_check_timer_start(SPD2010_TINT_CHK_TIMER, ftdev);
        return;
    }

    if (ftdev->work_procedure != TS_NO_WORK) {
        ssl_dbg_msg("other process occupied (%d)",
                ftdev->work_procedure);
        up(&ftdev->work_procedure_lock);
        return;
    }

ts_disable_irq();
    ftdev->work_procedure = TS_TINT_CHK_TIMER_WORK;

    ssl_dbg_msg("TINT CHECK TIMER(%d) %lu - %lu = %lu", HZ,
        jiffies, ftdev->abnormal_check_time,
        jiffies - ftdev->abnormal_check_time);

    if ((jiffies - ftdev->abnormal_check_time) >
        (HZ * SPD2010_CHECK_ESD_TIMER)) {
        ssl_dbg_msg("tint check Timer expired");
#if 1
        /* FORCE UPGRADE */
        ssl_report_release(ftdev);
        ssl_dbg_msg("Reset for forced upgrade");
        ssl_power_control(ftdev, POWER_RESET);
        mdelay(5);

        ssl_dbg_msg("Start forced upgrade");
        ssl_fw_force_update(ftdev);
#endif
        mdelay(5);
        ftdev->work_procedure = TS_NO_WORK;
    ts_enable_irq();
        up(&ftdev->work_procedure_lock);
#ifndef HOST_IF_I2C_WITHOUT_EFLASH
        ssl_power_control(ftdev, POWER_RESET);
#endif
        return;
    }

    ftdev->work_procedure = TS_NO_WORK;

ts_enable_irq();
    up(&ftdev->work_procedure_lock);
    ssl_info_msg("=== tint check tmr queue work --");
    return;

//fail_chksum_time_out_init:
    ssl_info_msg("tint check tmr work : restart error");
    ftdev->work_procedure = TS_NO_WORK;
    ts_enable_irq();
    up(&ftdev->work_procedure_lock);
    tint_check_timer_start(SPD2010_TINT_CHK_TIMER, ftdev);
out_init:
    return;
}


/* get TCI1 fail reason */
static inline s32 ts_read_TCI1_Fail_reason(struct ssl_device *dev)
{
    int err = 0;
    u16 buff[3] = {0,};
    u8 *tmp = NULL;
    int fail_count = 0;
    int i=0;

    err = ts_read_data(dev->client, SPD2010_TCI1_FAIL_REASON, (u8*)buff, 6);

    if (err < 0) {
        ssl_dbg_msg("error : TCI1 Fail reason");
        return -EAGAIN;
    }

    tmp = (u8 *)buff;
    fail_count = tmp[0];
    ssl_warn_msg("Fail Count : %d", fail_count);

    for (i = 0; i < fail_count; i++)
        ssl_warn_msg("[%d] %d", i, tmp[i+1]);

    return err;
}

/* get TCI2 fail reason */
static inline s32 ts_read_TCI2_Fail_reason(struct ssl_device *dev)
{
    int err = 0;
    u16 buff[3] = {0,};
    u8 *tmp = NULL;
    int fail_count = 0;
    int i=0;

    err = ts_read_data(dev->client, SPD2010_TCI2_FAIL_REASON, (u8*)buff, 6);

    if (err < 0) {
        ssl_dbg_msg("error : TCI2 Fail reason");
        return -EAGAIN;
    }

    tmp = (u8 *)buff;
    fail_count = tmp[0];
    ssl_warn_msg("Fail Count : %d", fail_count);

    for (i = 0; i < fail_count; i++)
        ssl_warn_msg("[%d] %d", i, tmp[i+1]);

    return err;
}

static ssize_t str_fail_reason(struct device *dev,
    struct device_attribute *attr, const char *buf, size_t count)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct ssl_device *ftdev = i2c_get_clientdata(client);

    if (count > 0) {
        if (buf[0] == 0x31) {
            ts_read_TCI1_Fail_reason(ftdev);
        } else {
            ts_read_TCI2_Fail_reason(ftdev);
        }
    }

    return count;
}

static DEVICE_ATTR(fail_reason, S_IRUGO, NULL, str_fail_reason);

/* get the version info use kernel command. */
static ssize_t str_read_version(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    char tmp_str[128] = {0};
    char ssd_return_str[512] = {0};
    char hex_str1[5]={0};
    char hex_str2[5]={0};
    int ret, displayversion;

    displayversion=ssl_get_version(misc_dev->client, &misc_dev->fw_version);

    memset(ssd_return_str, 0 ,sizeof(ssd_return_str));
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "################################\n");strcat(ssd_return_str, tmp_str);

    memset(tmp_str, 0 ,sizeof(tmp_str));
    if(displayversion>=0)
    {
        sprintf(tmp_str, " Display Version :[%d]\n",displayversion);
    }
    else
    {
        sprintf(tmp_str, " Display Version : FAIL\n");
    }

    strcat(ssd_return_str, tmp_str);
//	memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, " Display Version : 0x%08x\n",misc_dev->fw_version.display_version);strcat(ssd_return_str, tmp_str);
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "  Driver Version : %s\n",DRIVER_VRESION);strcat(ssd_return_str, tmp_str);
    hex_str1[0] = (misc_dev->fw_version.productID01&0xFF000000)>>24;
    hex_str1[1] = (misc_dev->fw_version.productID01&0x00FF0000)>>16;
    hex_str1[2] = (misc_dev->fw_version.productID01&0x0000FF00)>>8;
    hex_str1[3] = (misc_dev->fw_version.productID01&0x000000FF)>>0;
    hex_str2[0] = (misc_dev->fw_version.productID02&0xFF000000)>>24;
    hex_str2[1] = (misc_dev->fw_version.productID02&0x00FF0000)>>16;
    hex_str2[2] = (misc_dev->fw_version.productID02&0x0000FF00)>>8;
    hex_str2[3] = (misc_dev->fw_version.productID02&0x000000FF)>>0;
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "      Product ID : 0x%08x(%4s) 0x%08x(%4s)\n",misc_dev->fw_version.productID01, hex_str1, misc_dev->fw_version.productID02, hex_str2);strcat(ssd_return_str, tmp_str);
    hex_str1[0] = (misc_dev->fw_version.ICName01&0xFF000000)>>24;
    hex_str1[1] = (misc_dev->fw_version.ICName01&0x00FF0000)>>16;
    hex_str1[2] = (misc_dev->fw_version.ICName01&0x0000FF00)>>8;
    hex_str1[3] = (misc_dev->fw_version.ICName01&0x000000FF)>>0;
    hex_str2[0] = (misc_dev->fw_version.ICName02&0xFF000000)>>24;
    hex_str2[1] = (misc_dev->fw_version.ICName02&0x00FF0000)>>16;
    hex_str2[2] = (misc_dev->fw_version.ICName02&0x0000FF00)>>8;
    hex_str2[3] = (misc_dev->fw_version.ICName02&0x000000FF)>>0;
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "         IC Name : 0x%08x(%4s) 0x%08x(%4s)\n",misc_dev->fw_version.ICName01, hex_str1, misc_dev->fw_version.ICName02, hex_str2);strcat(ssd_return_str, tmp_str);
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "      Resolution : %d X %d\n", misc_dev->ftconfig->max_x, misc_dev->ftconfig->max_y);strcat(ssd_return_str, tmp_str);
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "       Node Info : %d X %d\n", misc_dev->ftconfig->x_node, misc_dev->ftconfig->y_node);strcat(ssd_return_str, tmp_str);
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "     Point Count : %d\n", misc_dev->ftconfig->using_point);strcat(ssd_return_str, tmp_str);
    memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "#################################\n");strcat(ssd_return_str, tmp_str);

    ret = snprintf(buf, PAGE_SIZE, "%s\n", ssd_return_str);
    return ret;
}

static DEVICE_ATTR(version, S_IRUGO, str_read_version, NULL);

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
static ssize_t class_ts_info_show(struct class *class,
        struct class_attribute *attr, char *buf)
{
    //    struct ssl_version *fw_version = fw_get_version();

    return sprintf(buf,"Solomon FW version: 0x%x\n", misc_dev->fw_version.display_version);
}

static CLASS_ATTR(ts_info, S_IRUSR, class_ts_info_show, NULL);
#endif

static ssize_t ssl_esd_time(struct device *dev, struct device_attribute *attr, 
    const char *buf, size_t count)
{
#if ESD_TIMER_ENABLE
//	struct i2c_client *client = to_i2c_client(dev);
//	struct ssl_device *ftdev = i2c_get_clientdata(client);
    struct ssl_device *ftdev = misc_dev;

    if(ftdev == NULL) return -1; 

        if (count > 0) {
            if (buf[0] == '0') {
                if (ftdev->use_esd_tmr) {
                    ssl_warn_msg("esd timer stop");
                    esd_timer_stop(ftdev);
                    ftdev->use_esd_tmr = 0;
                }
            } else {
                ssl_warn_msg("esd timer start");
                ftdev->use_esd_tmr = 1;
                esd_checktime_init(ftdev);
                esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
            }
    }
#endif
    return count;
}

static DEVICE_ATTR(esdtime, S_IRUGO, NULL, ssl_esd_time);

/* get x, y node count */
static inline s32 ts_read_node(struct i2c_client *client, u8 *node_x,
        u8 *node_y)
{
    int err = 0;

    err = ts_read_data(client, SPD2010_TOTAL_X_NODE, node_x, 2);

    if (err < 0) {
        ssl_warn_msg("error : read x node");
        return -EAGAIN;
    }
    ssl_dbg_msg("x node : %d", *node_x);

    err = ts_read_data(client, SPD2010_TOTAL_Y_NODE, node_y, 2);
    if (err < 0) {
        ssl_warn_msg("error : read y node");
        return -EAGAIN;
    }
    ssl_dbg_msg("y node : %d", *node_y);

    return err;
}


/* send the clear command to TMC */
static inline s32 int_clear_cmd(struct i2c_client *client)
{
    int val = 0x01;

    return ts_write_data(client, SPD2010_INT_CLEAR_CMD, (u8 *)&val, 2);

    ssl_dbg_msg("#### int clear cmd done ####");
}

/* Check interrupt pin */
static s32 int_pin_check(struct ssl_device *ftdev, int retry)
{
    int ret = 0;

    if (ftdev == NULL)
        return 0;

    if (retry == 0)
        return 0;

    do {
        if (gpio_get_value(ftdev->int_pin) == 0)
            break;

        mdelay(1);
    } while ((retry--) > 0);

    if (retry < 1)
        ret = -1;

    return ret;
}

#if 0

static s32 ssl_set_TP_orientation(struct ssl_device *ftdev, u8 num)
{
    int err;

    err = ts_write_data(ftdev->client,
            0x60, (u8 *)&(num), 2);

    if (err < 0)
        ssl_warn_msg("Fail to set TP orientation");

    return err;
}


static s32 ssl_set_finger_num(struct ssl_device *ftdev, u8 num)
{
    int err;

    err = ts_write_data(ftdev->client,
            0x62, (u8 *)&(num), 2);

    if (err < 0)
        ssl_warn_msg("Fail to set finger number");

    return err;
}

static s32 ssl_2p2_dv609_update(struct ssl_device *ftdev)
{
int err;
u8 value1[4] = {0x01,0x00,0x01,0x00};
u8 value2[8] = {0x64,0x00,0x64,0x00,0x64,0x00,0x80,0x00};
err = ts_write_data(ftdev->client, 0x116, &value1[0], 4);
err |= ts_write_data(ftdev->client,0x106, &value2[0], 8);

if (err < 0)
    ssl_warn_msg("Fail to update dv109 version");

return err;
}


static s32 ssl_set_LPM_INIT_CNT(struct ssl_device *ftdev, u16 value)
{
    int err;

    err = ts_write_data(ftdev->client,
            0x1c4, (u8 *)&(value), 2);

    if (err < 0)
        ssl_warn_msg("Fail to set LPM_INIT_CNT.");

    return err;
}

int set_TP_LPM_tap_cnt(int num)   //1: single tap   2: double tap

{
int val = num;
return ts_write_data(misc_dev->client, 0x1e0,(u8 *)&val, 2);
}

int set_TP_LPM_sensitivity(int sens)   

{
int val = sens;
return ts_write_data(misc_dev->client, 0x1c6,(u8 *)&val, 2);
}

#endif 

#if 1 // ESD_TIMER_ENABLE
/* ESD Timer set to TMC
* value : frame count. if you want to set 2sec, you should input 120(60x2).
*/
static s32 ssl_set_esdtime(struct ssl_device *ftdev, u16 value)
{
    int err;

    ssl_warn_msg("ESD Time : %d", value);

    err = ts_write_data(ftdev->client,
            SPD2010_ESD_TIME, (u8 *)&(value), 2);

    if (err < 0)
        ssl_warn_msg("Fail to set ESD Time.");

    return err;
}
#endif

static s32 ssl_set_AFE_limit(struct ssl_device *ftdev,
    u16 max_value, u16 min_value)
{
    int err=0;

    ssl_dbg_msg("AFE limit : %d to %d",
        min_value, max_value);

    err = ts_write_data(ftdev->client,
        SPD2010_AFE_MAX_LIMIT, (u8 *)&(max_value), 2);

    if (err < 0)
        ssl_dbg_msg("Fail to set AFE Max limit");

    err = ts_write_data(ftdev->client,
        SPD2010_AFE_MIN_LIMIT, (u8 *)&(min_value), 2);

    if (err < 0)
        ssl_dbg_msg("Fail to set AFE Min limit");

    return err;
}


#ifdef SUPPORT_LPM
static inline s32 lpm_end(struct ssl_device *ftdev)
{
    s32 ret = 0;
    return ret;
}

static inline s32 lpm_end_clear(struct ssl_device *ftdev)
{
    int err = 0;
    int retry = 500;

    err = int_pin_check(ftdev, retry);
    int_clear_cmd(ftdev->client);

    return err;
}

static inline s32 lpm_end2(struct ssl_device *ftdev)
{
    s32 ret = 0;
    return ret;
}
#endif	/* SUPPORT_LPM */

static s32 ssl_set_mptest_alone(struct ssl_device *ftdev, u16 value)
{
    int err = 0;

    ts_disable_irq();

    down(&ftdev->work_procedure_lock);

    if (ftdev->work_procedure != TS_NO_WORK) {
        ssl_info_msg("other process occupied.. (%d)\n",
        ftdev->work_procedure);
    ts_enable_irq();
        up(&ftdev->work_procedure_lock);
        return -1;
    }

    ftdev->work_procedure = TS_SET_MODE;

    ssl_set_mptest(ftdev, value);

    ftdev->work_procedure = TS_NO_WORK;
    ts_enable_irq();
    up(&ftdev->work_procedure_lock);

    return err;
}

static ssize_t spd2010_attr_mptest(struct device *dev,
    struct device_attribute *attr,
    const char *buf, size_t count)
{
//	struct i2c_client *client = to_i2c_client(dev);
//	struct ssl_device *ftdev = i2c_get_clientdata(client);
    struct ssl_device *ftdev = misc_dev;
    u16 mode = 0;
    unsigned int data;
    const char *receive_buf=buf;

    if(ftdev == NULL) return -1;

    if (count > 0) {
    sscanf(receive_buf, "0x%x", &data);
    mode = (u16)data; 
    ssl_dbg_msg("MODE : 0x%x", mode);

    ssl_set_mptest_alone(ftdev, mode);
    
    // int_clear_cmd(ftdev->client);

    ftdev->ftdata->queue_front = 0;
    ftdev->ftdata->queue_rear = 0;

        if (mode == MPTEST_STOP) {
//       ssl_set_swcmd(ftdev->client, SPD2010_SW_RESET);
            m_mp_total_count = -1;
            m_mp_cur_count = 0;
            m_mp_calldealy = 0;
        } else {
        
            m_mp_total_count = -1;
            m_mp_cur_count = 0;
            if (mode >= MPTEST_LPM_NC_RANGE ||
                mode <= MPTEST_LPM_LC_RANGE)
                m_mp_total_count = 10;

            if (mode >= MPTEST_LPM_NC_RANGE &&
                mode <= MPTEST_LPM_LC_JITTER)
                m_mp_skip_count = 100;
            else
                m_mp_skip_count = 0;
        }
    
    }

    return count;
}

static DEVICE_ATTR(mptest, S_IRUGO, NULL, spd2010_attr_mptest);

static s32 spd2010_set_touchmode(u16 value)
{
    int err;
    int retry = 3;

    ts_disable_irq();
int_clear_cmd(misc_dev->client);

    ssl_dbg_msg("write data (set touchmode)");

    misc_dev->work_procedure = TS_NO_WORK;

    down(&misc_dev->work_procedure_lock);

    if (misc_dev->work_procedure != TS_NO_WORK) {
        ssl_dbg_msg("other process occupied.. (%d)\n",
                misc_dev->work_procedure);
        ts_enable_irq();
        up(&misc_dev->work_procedure_lock);
        return -1;
    }

    misc_dev->work_procedure = TS_SET_MODE;
retry:
    err = ts_write_data(misc_dev->client,
            SPD2010_TOUCH_MODE, (u8 *)&(value), 2);
    if (err < 0)
        ssl_dbg_msg("Fail to set TOUCH_MODE %d."
                , misc_dev->touch_mode);

    err = ts_read_data(misc_dev->client,
            SPD2010_TOUCH_MODE, (u8 *)&(misc_dev->touch_mode), 2);
    if (err < 0)
        ssl_dbg_msg("err : read touch_mode");

    ssl_info_msg("touch mode %d %d", value, misc_dev->touch_mode);
    if (value != misc_dev->touch_mode) {
        ssl_dbg_msg("touch mode set fail!!!");
        if ((retry--) > 0) {
            ssl_dbg_msg("retry!!");
            goto retry;
        }
    }

    m_point_skip_time = jiffies;

    misc_dev->work_procedure = TS_NO_WORK;

int_clear_cmd(misc_dev->client);
    ts_enable_irq();
    up(&misc_dev->work_procedure_lock);

    return err;
}

static ssize_t ssl_touchmode(struct device *dev, struct device_attribute *attr,
    const char *buf, size_t count) 
{
    u16 t = 0, i = 0;

    if (count > 0) {
        for (i = 0; i < count-1; i++)
            t = t*10 + buf[i] - '0';

        ssl_dbg_msg("touch mode : %d", t);
    
    spd2010_set_touchmode(t);
    }

    return count;
}

static DEVICE_ATTR(touchmode, S_IRUGO, NULL, ssl_touchmode);


static ssize_t ssl_rawdata_show(struct device *dev, struct device_attribute *attr, char *buf)
{
u8 *u8Data, i=0, j=0; 
u16 drive = misc_dev->ftconfig->x_node;
u16 sense = misc_dev->ftconfig->y_node;
int ret;

char tmp_str[32] = {0};
short tmp_rawdata[SPD2010_MAX_NODE] = {0};
memset(ssd_return_str, 0 ,sizeof(ssd_return_str));

u8Data = get_front_queue_buff(misc_dev->ftdata);

if (u8Data == NULL) {
    sprintf(ssd_return_str, "raw data buffer is empty\n");
    ssl_err_msg("raw data buffer is empty");
    goto read_rawdata_out;
}

ssl_rawdata_dump(u8Data);

memcpy(tmp_rawdata, u8Data+ALL_HEADER_SIZE, SPD2010_MAX_NODE*2);

memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str, "\n    "); strcat(ssd_return_str, tmp_str);

for(i=0; i<drive;i++)
{
    memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str,"%4d ", i); strcat(ssd_return_str, tmp_str);
}   
memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str, "\n"); strcat(ssd_return_str, tmp_str);
for (i = 0; i < sense; i++) {
    memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str,"[%2d] ", i); strcat(ssd_return_str, tmp_str);
    for (j = 0; j < drive; j++) {
    memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str,"%4d ", (short)(tmp_rawdata[i*drive+j]&0xFFFF)); strcat(ssd_return_str, tmp_str);
    }
    memset(tmp_str, 0 ,sizeof(tmp_str)); sprintf(tmp_str, "\n"); strcat(ssd_return_str, tmp_str);
}  

read_rawdata_out:
ret = snprintf(buf, PAGE_SIZE, "%s\n", ssd_return_str);
    return ret;
}

static ssize_t ssl_rawdata_mode_store(struct device *dev, struct device_attribute *attr,
    const char *buf, size_t count)
{
    u16 t = 0, i = 0;
    if (count > 0) {
        for (i = 0; i < count-1; i++)
            t = t*10 + buf[i] - '0';
        ts_disable_irq();
    misc_dev->ftdata->queue_front = 0;
    misc_dev->ftdata->queue_rear = 0;
    misc_dev->ftdata->queue_size = 0;
    spd2010_set_touchmode(t);
    int_clear_cmd(misc_dev->client);
    ts_enable_irq();
    msleep(200);
    spd2010_set_touchmode(0);
    }
return count;
}

static DEVICE_ATTR(rawdata, 0660, ssl_rawdata_show, ssl_rawdata_mode_store);


/* send sleep-in command to TMC */
static s32 spd2010_set_sleepin(struct ssl_device *ftdev)
{
    int err = 0x00;
#if 0
    u16 value = 0x00;
    int retry = 5;

    do {
        err = ts_write_data(misc_dev->client,
                SSL_SLEEP_IN, (u8 *)&(value), 2);

        if (err >= 0)
            break;

        ssl_warn_msg("Fail to set SSL_SLEEP_IN.");
        mdelay(1);
    } while ((retry--) > 0);
#endif
    return err;
}

/* send sleep-out command to TMC */
static s32 spd2010_set_sleepout(struct ssl_device *ftdev)
{
    int err = 0x00;
ssl_power_control(ftdev, POWER_RESET);
spd2010_quick_startup(ftdev);
    return err;
}

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
static s32 spd2010_fw_run_in_sram(struct ssl_device *ftdev)
{
    int err = 0;
    struct file *src;
    mm_segment_t oldfs;
    size_t fw_size = 0, read_size = 0;
    u8 *fw_data = NULL;

    if(ftdev == NULL) return -1;
    
        oldfs = get_fs();
        set_fs(KERNEL_DS);

        src = filp_open(FW_FULL_PATH_WITH_DIRECTORY, O_RDONLY,
            S_IRUSR|S_IRGRP|S_IROTH);
        
        fw_size = src->f_path.dentry->d_inode->i_size;
        
        fw_data = kzalloc(fw_size, GFP_KERNEL);
        read_size = vfs_read(src, (char __user *)fw_data,
            fw_size, &src->f_pos);

        ssl_power_control(ftdev, POWER_ON_SEQUENCE);
        
        udelay(5);

        err = spd2010_startup_sram(ftdev, fw_data, fw_size);

        if (err < 0) {
            ssl_dbg_msg("==spd2010_startup fail");
            return err;
        } else {
            /* Disable CPU PM Access */
            ssl_dbg_msg("Disable CPU PM Access");
            err = SE_GAMMA_LL_WRITE_IC_REG_BIOS(misc_dev->client,
                ENABLE_CPU_PM_ACCESS, 0x0);

            if (err < 0) {
                ssl_dbg_msg("Enable cpu pm access fail");
                return err;
            }

            msleep(1);

            /* CPU Start with SRAM CMD */
            ssl_dbg_msg("CPU Start with SRAM CMD");
            i2c_write_bios_cmd(ftdev->client, 0x0004, 0x0002);

            msleep(1);

            err = spd2010_cpu_run();
            if (err < 0) {
                ssl_dbg_msg("==CPU Run failed");
                return err;
            } else {
                ssl_dbg_msg("CPU Run done");
                init_startup_flag = 1;
            }
        }

    return err;
}
#endif


/* IOCTL Driver */
static int ts_misc_fops_open(struct inode *inode, struct file *file)
{
    return 0;
}

static int ts_misc_fops_release(struct inode *inode, struct file *file)
{
    return 0;
}

static long ts_misc_fops_ioctl(struct file *filp,
        unsigned int cmd, unsigned long arg)
{
    void __user *argp = (void __user *)arg;

    struct _raw_ioctl raw_ioctl;
    struct _reg_ioctl reg_ioctl;
    struct _down_ioctl down_ioctl;
    struct _mp_ioctl mp_ioctl;
#ifdef SUPPORT_APP_MPTEST
struct _mptest_ioctl mptest_ioctl;
u8 SNL_buf[4] = {0};
#endif 

    u8 *u8Data;
    int ret = 0;
    u16 val;
    int nval = 0;
    //u8 send_cmd[2] = {0x00, 0x00};
    u8 dp_ver[24];
    char data[256];
    u8 reg_buf[600];
    u8 rdata[1152];
    int i;
    //int retry_cnt = 10;

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
    int err = 0;
    struct file *src;
    mm_segment_t oldfs;
    size_t fw_size = 0, read_size = 0;
    u8 *fw_data = NULL;
#endif

    for (i = 0; i < 1152; i++)
        rdata[i] = 1;

    if (misc_dev == NULL) {
        pr_info("misc_dev is NULL");
        return -1;
    }

    switch (cmd) {
    case TOUCH_IOCTL_TINT_OUTPUT:
        ssl_dbg_msg("============> goto BIOS\n");
        ssl_TINT_forcebios();
        break;

    case TOUCH_IOCTL_GET_FW_VERSION:
        ret = ts_read_data(misc_dev->client,
            SPD2010_DISPLAY_VERSION, 
            (u8 *)(dp_ver), 20);

        if (ret < 0) {
            ssl_dbg_msg("display version read fail");
            return -1;
        }

        mdelay(10);

        if (copy_to_user(argp, dp_ver, sizeof(dp_ver)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_GESTURE:
        break;

    case TOUCH_IOCTL_GET_DATA_VERSION:
        ret = misc_dev->ftconfig->data_ver;
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_X_RESOLUTION:
        ret = misc_dev->ftconfig->max_x;
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_Y_RESOLUTION:
        ret = misc_dev->ftconfig->max_y;
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_X_NODE_NUM:
        ret = misc_dev->ftconfig->x_node;
        pr_info("send to apk : x node %d", ret);
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_Y_NODE_NUM:
        ret = misc_dev->ftconfig->y_node;
        pr_info("send to apk : y node %d", ret);
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;

        break;

    case TOUCH_IOCTL_GET_TOTAL_NODE_NUM:
        ret = misc_dev->ftconfig->total_size;
        pr_info("send to apk : total size %d", ret);
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;
        break;

    case TOUCH_IOCTL_GET_I2C_UPLOAD_SIZE:
        ret = misc_dev->ftconfig->i2c_length;
        pr_info("send to apk : i2c size %d", ret);
        if (copy_to_user(argp, &ret, sizeof(ret)))
            return -1;

        break;

    case TOUCH_IOCTL_SET_TOUCH_MODE:
        if (copy_from_user(&nval, argp, 2))
            return -1;
        ssl_dbg_msg("Touch Mode : %d", nval);
        return spd2010_set_touchmode((u16)nval);

    case TOUCH_IOCTL_SW_RESET:
        ssl_dbg_msg("SW reset");
        break;

    case TOUCH_IOCTL_HW_RESET:
        ssl_dbg_msg("  SPD2010 Init cmd send");
        if (probe_done_flag == 1) {

#if ESD_TIMER_ENABLE
        if (misc_dev->use_esd_tmr)
        esd_timer_stop(misc_dev);
#endif
            init_startup_flag = 0;

            spd2010_reset(); /* device reset */

            if (gpio_get_value(misc_dev->int_pin)) {
                /*interrupt pin is high, not valid data.*/
                ssl_info_msg("touch interrupt pin is high");
                return -1;
            } else {
                ret = spd2010_startup(misc_dev);
            }
        
            if (ret < 0) {
                ssl_dbg_msg(
                    "  spd2010 startup failed");
                return ret;
            }
        
#if ESD_TIMER_ENABLE
        if (SPD2010_CHECK_ESD_TIMER == 1)
            val = 30;
        else
            val = (SPD2010_CHECK_ESD_TIMER - 1) * 60;

        ret = ssl_set_esdtime(misc_dev, val);

        if (misc_dev->use_esd_tmr) {
            esd_checktime_init(misc_dev);
            esd_timer_start(SPD2010_CHECK_ESD_TIMER,
            misc_dev);
            ssl_dbg_msg("esd timer start");
        }
#endif
        
        } else {
            ssl_dbg_msg("  device driver load fail");
            return -1;
        }
        break;

    case TOUCH_IOCTL_MP_TEST:
        ts_disable_irq();
        misc_dev->work_procedure = TS_SET_MODE;

        if (copy_from_user(&mp_ioctl,
            argp, sizeof(struct _mp_ioctl)))
            return -1;

        ssl_dbg_msg("MP TEST Mode : %d",
            mp_ioctl.mode);
        ssl_dbg_msg("MP TEST Count : %d",
            mp_ioctl.count);
        ssl_dbg_msg("MP TEST delay : %d",
            mp_ioctl.calldelay);
        ssl_dbg_msg("MP TEST needback : %d",
            mp_ioctl.needback);

        if (mp_ioctl.mode == 0) {
            ssl_dbg_msg("------------ Stop mp mode");

            /* change MP mode */
            if (misc_dev->mptest_mode != MPTEST_STOP)
                ssl_set_mptest(misc_dev, MPTEST_STOP);  

            m_mp_total_count = -1;
            m_mp_cur_count = 0;
            m_mp_calldealy = 0;
            m_mp_needback = 0;
            ret = 0;
        } else {
            misc_dev->mptest_mode = (mp_ioctl.mode |
                        MPTEST_READY_START);
            m_mp_total_count = mp_ioctl.count;
            m_mp_calldealy = mp_ioctl.calldelay;
            m_mp_needback = mp_ioctl.needback;

            misc_dev->ftdata->queue_front = 0;
            misc_dev->ftdata->queue_rear = 0;

            m_mp_cur_count = m_mp_total_count;
            m_mp_skip_count = 10;

            int_clear_cmd(misc_dev->client);
            mdelay(m_mp_calldealy);

            ssl_dbg_msg("MP1 Mode:%d",
                misc_dev->mptest_mode);
            ssl_dbg_msg("MP1 Count : %d",
                m_mp_total_count);
            ssl_dbg_msg("MP1 delay : %d",
                m_mp_calldealy);
            ssl_dbg_msg("MP1 needback : %d",
                m_mp_needback);

            /* mp initialize status */
            m_mp_status = 0;
            ts_write_data(misc_dev->client,
                    SPD2010_MP_TEST,
                    (u8 *)&mp_ioctl.mode, 2);
        }

        misc_dev->work_procedure = TS_NO_WORK;
        ts_enable_irq();
        return ret;

    case TOUCH_IOCTL_GET_REG:
        down(&misc_dev->work_procedure_lock);
        if (misc_dev->work_procedure != TS_NO_WORK) {
            ssl_info_msg("other process occupied.. (%d)\n",
                misc_dev->work_procedure);
            up(&misc_dev->work_procedure_lock);
            return -1;
        }

        misc_dev->work_procedure = TS_SET_MODE;

        if (copy_from_user(&reg_ioctl,
                    argp, sizeof(struct _reg_ioctl))) {
            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ssl_dbg_msg("error : copy_from_user\n");
            return -1;
        }

        val = 0;
        if (ts_read_data(misc_dev->client,
                    reg_ioctl.addr, (u8 *)&val, 2) < 0)
            ret = -1;

        nval = (int)val;

        if (copy_to_user(reg_ioctl.val,
            (u8 *)&nval, sizeof(nval))) {
            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ssl_dbg_msg("error : copy_to_user\n");
            return -1;
        }

        ssl_info_msg("read : reg addr = 0x%x, val = 0x%x",
                reg_ioctl.addr, nval);

        misc_dev->work_procedure = TS_NO_WORK;
        up(&misc_dev->work_procedure_lock);
        return ret;

    case TOUCH_IOCTL_SET_REG:
        down(&misc_dev->work_procedure_lock);
        if (misc_dev->work_procedure != TS_NO_WORK) {
            ssl_dbg_msg("other process (%d), 0x%x, 0x%x",
                    misc_dev->work_procedure,
                    reg_ioctl.addr, val);
            up(&misc_dev->work_procedure_lock);
            return -1;
        }

        misc_dev->work_procedure = TS_SET_MODE;

        if (copy_from_user(&reg_ioctl,
                    argp, sizeof(struct _reg_ioctl))) {
            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ssl_dbg_msg("error : copy_from_user\n");
            return -1;
        }

        if (copy_from_user(&val, reg_ioctl.val, 2)) {
            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ssl_dbg_msg("error : copy_from_user\n");
            return -1;
        }

        if (ts_write_data(misc_dev->client,
                    reg_ioctl.addr, (u8 *)&val, 2) < 0)
            ret = -1;

        ssl_info_msg("write : reg addr = 0x%x, val = 0x%x",
                reg_ioctl.addr, val);

        misc_dev->work_procedure = TS_NO_WORK;
        up(&misc_dev->work_procedure_lock);
        return ret;

    case TOUCH_IOCTL_GET_GRAPH_DATA:
        down(&misc_dev->work_procedure_lock);
        if (misc_dev->work_procedure != TS_NO_WORK) {
            ssl_dbg_msg("other process occupied.. (%d)\n",
                    misc_dev->work_procedure);
            up(&misc_dev->work_procedure_lock);
            return -1;
        }

        misc_dev->work_procedure = TS_SET_MODE;

        if (copy_from_user(&reg_ioctl,
                    argp, sizeof(struct _reg_ioctl))) {
            ssl_dbg_msg("error : copy_from_user\n");
            ret = -1;
            goto out_graph;
        }

        val = 0;
        if (ts_read_data(misc_dev->client,
                    reg_ioctl.addr, (u8 *)data, 64) < 0) {
            ret = -1;
            goto out_graph;
        }

        if (copy_to_user(reg_ioctl.val, (u8 *)&data, 64)) {
            ssl_dbg_msg("error : copy_to_user\n");
            ret = -1;
        }

        ssl_info_msg("read : reg addr = 0x%x", reg_ioctl.addr);
out_graph:
        misc_dev->work_procedure = TS_NO_WORK;
        up(&misc_dev->work_procedure_lock);
        return ret;

    case TOUCH_IOCTL_QUEUE_CLEAR:
        misc_dev->ftdata->queue_front = 0;
        misc_dev->ftdata->queue_rear = 0;
        /* renewal queue */
        misc_dev->ftdata->queue_size = 0;

        ssl_dbg_msg("Rawdata queue clear!!!\n");
        return ret;

    case TOUCH_IOCTL_GET_RAW_DATA:
#ifdef SUPPORT_APP_MPTEST
    if (misc_dev->touch_mode == TOUCH_POINT_MODE && misc_dev->mptest_mode == MPTEST_STOP){
#else      
        if (misc_dev->touch_mode == TOUCH_POINT_MODE) {
#endif          
            ssl_dbg_msg("error : POINT mode --");
            return -1;
        }

        if (copy_from_user(&raw_ioctl,
                    argp, sizeof(raw_ioctl))) {
            ssl_dbg_msg("error : copy_from_user");
            return -1;
        }

        u8Data = get_front_queue_buff(misc_dev->ftdata);

    if (u8Data == NULL) {
        ssl_dbg_msg("rawdata queue is empty");
        return -1;
    }

    ssl_dbg_msg("copying one frame raw data, size(%d)", mTotal_size);

        if (copy_to_user(raw_ioctl.buf,
                    u8Data, mTotal_size)) {
            ssl_dbg_msg("error : copy_to_user %d",
                    mTotal_size);
            return -1;
        }

        ret = get_queue(misc_dev->ftdata);
        if (ret == -1)
            ssl_dbg_msg("get_queue() - error return");

        return mTotal_size;

    case TOUCH_IOCTL_SET_DOWNLOAD:
        ssl_dbg_msg("enter ioctl download mode");
        ts_disable_irq();
        down(&misc_dev->work_procedure_lock);
        misc_dev->work_procedure = TS_IN_UPGRADE;

#if ESD_TIMER_ENABLE
        if (misc_dev->use_esd_tmr)
            esd_timer_stop(misc_dev);
        ssl_dbg_msg("esd timer stop");
#endif

        memset(&down_ioctl, 0, sizeof(struct _down_ioctl));

        if (copy_from_user(&down_ioctl,
                    argp, sizeof(struct _down_ioctl))) {

            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ts_enable_irq();
            ssl_dbg_msg("error : copy_from_user\n");
            return -1;
        }

        if (copy_from_user(&data,
                    down_ioctl.file, 256)) {
            misc_dev->work_procedure = TS_NO_WORK;
            up(&misc_dev->work_procedure_lock);
            ts_enable_irq();
            ssl_dbg_msg("error : copy_from_user\n");
            return -1;
        }

        ssl_dbg_msg("NAME : %s", down_ioctl.file);
        ssl_dbg_msg("SIZE : %d", down_ioctl.sz);

    spd2010_goto_bios();
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
        oldfs = get_fs();
        set_fs(KERNEL_DS);

        src = filp_open(down_ioctl.file, O_RDONLY,
            S_IRUSR|S_IRGRP|S_IROTH);
        
        fw_size = src->f_path.dentry->d_inode->i_size;
        
        fw_data = kzalloc(fw_size, GFP_KERNEL);
        read_size = vfs_read(src, (char __user *)fw_data,
            fw_size, &src->f_pos);

        spd2010_startup_sram(misc_dev, fw_data, fw_size);

        if (err < 0) {
            ssl_dbg_msg("==spd2010_startup fail");
            return err;
        } else {
            /* Disable CPU PM Access */
            ssl_dbg_msg("Disable CPU PM Access");
            err = SE_GAMMA_LL_WRITE_IC_REG_BIOS(misc_dev->client,
                ENABLE_CPU_PM_ACCESS, 0x0);

            if (err < 0) {
                ssl_dbg_msg("Enable cpu pm access fail");
                return err;
            }

            msleep(1);

            /* CPU Start with SRAM CMD */
            ssl_dbg_msg("CPU Start with SRAM CMD");
            i2c_write_bios_cmd(misc_dev->client, 0x0004, 0x0002);

            msleep(1);

            err = spd2010_cpu_run();
            if (err < 0) {
                ssl_dbg_msg("==CPU Run failed");
                return err;
            } else {
                ssl_dbg_msg("CPU Run done");
                init_startup_flag = 1;
            }
        }
#else
        /* HW Reset & Wait BIOS Interrupt */
//		spd2010_reset();

        /* Enter the download sequence */
        ret = ssl_firmware_update_byfile(misc_dev,
                down_ioctl.file);

        if (ret > 0)
            ssl_dbg_msg("firmware update by file failed");
        else
            ssl_dbg_msg(
        "===== firmware update by file succeed =====");

        /* CPU Restart */
        init_startup_flag = 0;
        spd2010_startup(misc_dev);
#endif

#if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr) {
        esd_checktime_init(misc_dev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
        ssl_dbg_msg("esd timer start");
    }
#endif

        misc_dev->work_procedure = TS_NO_WORK;
        up(&misc_dev->work_procedure_lock);
        ts_enable_irq();

        return ret;

    case TOUCH_IOCTL_GET_ALL_REG:
        ssl_dbg_msg("Get all register");

        if (copy_from_user(&reg_ioctl,
                    argp, sizeof(struct _reg_ioctl))) {
            ssl_dbg_msg("error : copy_from_user\n");
            ret = -1;
        }

        if (ts_read_data(misc_dev->client,
                    SPD2010_GET_REGISTER,
                    (u8 *)reg_buf, 600) < 0) {
            ssl_dbg_msg("error : get register fail");
            ret = -1;
        }

        if (copy_to_user(reg_ioctl.val, (u8 *)&reg_buf, 600)) {
            ssl_dbg_msg("error : copy_to_user");
            ret = -1;
        }
        break;
#ifdef SUPPORT_APP_MPTEST
    case TOUCH_IOCTL_APP_MP_TEST:
        ssl_dbg_msg("Set APP MP test mode");
        ts_disable_irq();
        down(&misc_dev->work_procedure_lock);

#if ESD_TIMER_ENABLE
            if (misc_dev->use_esd_tmr)
            esd_timer_stop(misc_dev);
            ssl_dbg_msg("esd timer stop");
#endif
        misc_dev->work_procedure = TS_SET_MODE;

        if (copy_from_user(&mptest_ioctl,
            argp, sizeof(struct _mptest_ioctl))) {
            ssl_dbg_msg("error : copy_from_user\n");
            ret = -1;
        }

        ssl_dbg_msg("MP TEST Mode : %d", mptest_ioctl.mode);
        ssl_dbg_msg("MP TEST is LPM mode : %d", mptest_ioctl.is_lpm);


        if(misc_dev->mptest_need_lpm != mptest_ioctl.is_lpm)
        {
            ssl_dbg_msg("MP TEST set LPM Mode: %d", mptest_ioctl.is_lpm);
            if(mptest_ioctl.is_lpm == 0)
                ssl_set_swcmd(misc_dev->client, 0x9000); //LPM OFF
            else
                ssl_set_swcmd(misc_dev->client, 0x9001); //LPM ON
            msleep(1000);
    //      msleep(1000);
            misc_dev->mptest_need_lpm = mptest_ioctl.is_lpm;
            ssl_set_swcmd(misc_dev->client,SPD2010_SW_RESET); //
            mdelay(10);
        }

        if(misc_dev->mptest_mode != mptest_ioctl.mode)
        {
                ssl_set_mptest(misc_dev,(u16)mptest_ioctl.mode);  
                msleep(5);

                if( misc_dev->mptest_mode == MPTEST_STOP)
                {
                ssl_set_swcmd(misc_dev->client,SPD2010_SW_RESET); 
                mdelay(10);
                }
                else
                {
                SNL_Read(misc_dev->client, (u8 *)SNL_buf);
                ssl_dbg_msg("SNL status[0x%x], length[0x%x]after set mptest mode", (SNL_buf[0] | (SNL_buf[1] << 8)), SNL_buf[2] | (SNL_buf[3] << 8));
                ssl_set_mptest(misc_dev,(u16)mptest_ioctl.mode);  //set MPtest mode again
                msleep(5);
                }
                int_clear_cmd(misc_dev->client);
                misc_dev->ftdata->queue_front = 0;
                misc_dev->ftdata->queue_rear = 0;
                misc_dev->mptest_mode = mptest_ioctl.mode;
                mdelay(20);
        }

#if ESD_TIMER_ENABLE
        if (misc_dev->use_esd_tmr && misc_dev->mptest_mode == MPTEST_STOP && misc_dev->mptest_need_lpm == 0 ) {
            esd_checktime_init(misc_dev);
            esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
            ssl_dbg_msg("esd timer start");
        }
#endif
        misc_dev->work_procedure = TS_NO_WORK;
        up(&misc_dev->work_procedure_lock);
        ts_enable_irq();
        return ret;
#endif
    default:
        break;
    }

    return 0;
}

static const struct file_operations ts_misc_fops = {
    .open = ts_misc_fops_open,
    .release = ts_misc_fops_release,
    .unlocked_ioctl = ts_misc_fops_ioctl,
};

static struct miscdevice touch_misc_dev = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "ssl_touch_misc",
    .fops = &ts_misc_fops,
};

/* power control */
static int ssl_power_control(struct ssl_device *ftdev, u8 mode)
{
    int err = 0;

    if (mode == POWER_OFF) {
    } else if (mode == POWER_ON) {
    } else if (mode == POWER_ON_SEQUENCE) {
        ssl_dbg_msg("POWER_SEQUENCE");
#ifdef SUPPORT_ESD_CHECKSUM
    ftdev->state_flag = 0;
#endif
        spd2010_reset();
    } else if (mode == POWER_RESET) {
#ifdef SUPPORT_ESD_CHECKSUM
    ftdev->state_flag = 0;
#endif
        spd2010_reset();
    }

    return err;
}

int ssl_TINT_forcebios(void)
{
    ssl_dbg_msg("forcebios test\n");
#if 0 //hklater   
    ts_disable_irq();
    gpio_direction_output(SPD2010_RESET_PIN, 0);
    gpio_direction_output(SPD2010_I2C_SCL, 0);

    gpio_direction_input(SPD2010_RESET_PIN);
    mdelay(3);
    gpio_direction_input(SPD2010_I2C_SCL);
    ts_enable_irq();
#endif 
return 0;
}

int ssl_set_swcmd(struct i2c_client *client, int cmd)
{
    return ts_write_data(client, SPD2010_SW_COMMAND,
        (u8 *)&cmd, 2);
}

int spd2010_reset(void)
{
    int retry = 200;
#if defined(SUPPORT_TOUCH_RESET_PIN_CTL)
    gpio_set_value(misc_dev->reset_pin, 1);
    msleep(5);
    gpio_set_value(misc_dev->reset_pin, 0);
    msleep(50);
    gpio_set_value(misc_dev->reset_pin, 1);
    msleep(10);
#endif
    if (misc_dev != NULL)
        int_pin_check(misc_dev, retry);
ssl_dbg_msg("TP reset done");

    return 0;
}

int spd2010_force_bios(void)
{
return spd2010_goto_bios();  
}

int spd2010_goto_bios(void)  
{
    int retry = 3;
    int val = 0x03, err;
    u8 TIC_Status[4] = {0, 0, 0, 0};
    ssl_dbg_msg("TP go to bios");
if (misc_dev == NULL)
    return -1;
go_bios_retry:

spd2010_reset();
msleep(10);

err = SNL_Read(misc_dev->client, (u8 *)TIC_Status);
if (err < 0) {
    ssl_dbg_msg("SnL read fail1");
}
ssl_dbg_msg("TIC status1 [0x%x][0x%x]", TIC_Status[0], TIC_Status[1]);

if(((TIC_Status[1] >> 6) & 1)== 0 && ((TIC_Status[1] >> 3) & 0x1) ==1) //CPU mode 
{
    ts_write_data(misc_dev->client,
        SPD2010_GOTO_BIOS, (u8 *)&val, 2);
    int_pin_check(misc_dev, 20);

    err = SNL_Read(misc_dev->client, (u8 *)TIC_Status);
    if (err < 0) {
        ssl_dbg_msg("SnL read fail2");
    }
    ssl_dbg_msg("TIC status2 [0x%x][0x%x]", TIC_Status[0], TIC_Status[1]);
}

if(((TIC_Status[1] >> 6) & 1)!= 1 || ((TIC_Status[1] >> 7) & 1)!= 0) // not bios mode/TIC busy
{
    ssl_err_msg("TIC NOT in Bios Mode");
    if(retry-- <=0)
        goto err_out;
    else
    {
            ssl_dbg_msg("go to bios retry");
            goto go_bios_retry;
    }
}
return 0;

err_out: 
return -1;
}

static int ssl_init(struct ssl_device *ftdev)
{
    int ret = 0;

    ret = ssl_init_config(ftdev);
    if (ret < 0) {
        ssl_dbg_msg("Read config failed");
        return ret;
    }

    return ret;
}

static int ssl_hw_init(void)
{
int ret = 0;

if (gpio_is_valid(misc_dev->reset_pin)) {
    ret = gpio_request(misc_dev->reset_pin, "reset_pin");
    if (ret) {
        pr_err("Unable to request reset_pin [%d]\n", misc_dev->reset_pin);
        goto err_pwr_off;
    }

    ret = gpio_direction_output(misc_dev->reset_pin, 0);
    if (ret) {
        pr_err("Unable to set direction for reset gpio [%d]\n", misc_dev->reset_pin);
        goto err_free_reset_pin;
    }
} else {
    pr_err("Invalid reset_pin [%d]!\n", misc_dev->reset_pin);
    ret = -EINVAL;
    goto err_pwr_off;
}

printk("## request reset pin\n");

#if 0
/* 这里的int_pin已经被 ssl_probe devm_gpiod_get 占用，无法被request */
if(gpio_is_valid(misc_dev->int_pin)){
    ret = gpio_request(misc_dev->int_pin, "int_pin");
    if (ret) {
        pr_err("Unable to request int_pin [%d] %d\n", misc_dev->int_pin, ret);
        ret = -EINVAL;
        goto err_pwr_off;
    }
    ret = gpio_direction_input(misc_dev->int_pin);
    if (ret) {
        pr_err("Unable to set direction for int_pin [%d]\n", misc_dev->int_pin);
        goto err_free_int_pin;
    }

} else {
    pr_err("Invalid int_pin [%d]!\n", misc_dev->int_pin);
    ret = -EINVAL;
    goto err_pwr_off;
}
#endif

return ret;

#if 0
err_free_int_pin:
    if (gpio_is_valid(misc_dev->int_pin))
        gpio_free(misc_dev->int_pin);
#endif

err_free_reset_pin:
    if (gpio_is_valid(misc_dev->reset_pin))
        gpio_free(misc_dev->reset_pin);
err_pwr_off:
    return ret;

}

static void ssl_hw_deint(void)
{
if (gpio_is_valid(misc_dev->reset_pin))
    gpio_free(misc_dev->reset_pin);
if (gpio_is_valid(misc_dev->int_pin))
    gpio_free(misc_dev->int_pin);

}

static int ssl_get_rawdata(struct ssl_device *ftdev, u8 *rawdata,
    int size)
{
    int err = 0;
    int sz = 0, len = 0;
    u8 *buffer = NULL;
    int max = 50;

    buffer = rawdata;
    sz = size;
    len = ftdev->ftconfig->i2c_length;	/* I2C length */

    while (sz > 0) {
        if (sz <= ftdev->ftconfig->i2c_length)
            len = sz;

        sz -= ftdev->ftconfig->i2c_length;
        err = ts_read_data(ftdev->client,
            SPD2010_RAW_DATA, buffer, len);

        if (err < 0) {
            ssl_dbg_msg("error : read raw data");
            break;
        }

        buffer = buffer + len;
        if (--max < 0) {
            err = -EAGAIN;
            break;
        }
    }

    return err;
}

static int ssl_get_rawdata_by_queue(struct ssl_device *ftdev)
{
    int err = 0;
    u8 *buffer = NULL;
    int sz = 0;
    struct spd2010_data *data = NULL;

    data = ftdev->ftdata;

    buffer = get_rear_queue_buff(data);

    if (buffer == NULL) {
        ssl_warn_msg("rawdata queue is full");
        err = -EAGAIN;
        goto out;
    }

    sz = (ftdev->ftconfig->x_node * ftdev->ftconfig->y_node) * 2;

    err = ssl_get_rawdata(ftdev, buffer, sz);

    put_queue(data);

out:
    return err;
}

int ssl_set_intflag(struct i2c_client *client, int flag)
{
    return ts_write_data(client, SPD2010_INT_FLAG,
        (u8 *)&flag, 2);
}


int ssl_set_mpmode(struct i2c_client *client, int mode)
{
    return ts_write_data(client, SPD2010_MP_TEST,
        (u8 *)&mode, 2);
}

int ssl_chk_mpmode(struct i2c_client *client, int mode)
{
    int err = 0;
    int retry_cnt = 2;
    u8 data[2] = {0};

    memset(data, 0, 2);

rd_retry:
    err = ts_read_data(client,
        SPD2010_MP_TEST, (u8 *)(data), 2);

    if (err < 0) {
        ssl_dbg_msg("error : read MPTest mode");
        if (retry_cnt-- > 0) {
            udelay(5);
            goto rd_retry;
        } else {
            return err;
        }
    } else {
        if (data[0] == mode)
            return 1;
        else
            return 0;
    }

    return err;
}

static s32 ssl_set_mptest(struct ssl_device *ftdev, u16 value)
{
    int err;

    err = ts_write_data(ftdev->client,
            SPD2010_MP_TEST, (u8 *)&(value), 2);
    if (err < 0)
        ssl_dbg_msg("Fail to set MP_TEST %d."
            , ftdev->mptest_mode);

    ftdev->mptest_mode = value;
    ftdev->ftdata->queue_front = 0;
    ftdev->ftdata->queue_rear = 0;


    ssl_dbg_msg("set mptest[0x%x]",ftdev->mptest_mode );
#if 0
    err = ts_read_data(ftdev->client,
            SPD2010_MP_TEST, (u8 *)&(ftdev->mptest_mode), 2);
    if (err < 0)
        ssl_dbg_msg("err : read MP_TEST");

    ssl_info_msg("touch mode %d %d", value, ftdev->mptest_mode);
#endif

    return err;
}


static int ssl_read_mpdata(struct ssl_device *ftdev,
        struct spd2010_data *data)
{
int ret = 0;
int err = 0;
int loop_status = 1;
int total_cnt = 0;
int hdp_nByte = 0;
int get_status = 0;
int snl_status = 0;
int snl_length = 0;
u8 snl_val[4] = {0,};

char *buffer;

memset(tempBuf, 0, 2000);

if (!ftdev || !data)
    return -EFAULT;

if (gpio_get_value(ftdev->int_pin)) {
    /*interrupt pin is high, not valid data.*/
    ssl_info_msg("read rawdata... inturrpt pin is high");
    return 0;
}

if (down_trylock(&ftdev->raw_data_lock)) {
    ssl_dbg_msg("fail to occupy sema(%s)", __func__);
    goto out;
}

#if ESD_TIMER_ENABLE
if (ftdev->use_esd_tmr) {
    /* ssl_dbg_msg("esd timer stop"); */
    esd_timer_stop(ftdev);
}
#endif

/* SnL Read */
err = SNL_Read(ftdev->client, (u8 *)snl_val);

snl_status = snl_val[0] | (snl_val[1] << 8);
snl_length = snl_val[2] | (snl_val[3] << 8);

if (snl_length > 0) {
    if (data->queue_size ==
        SPD2010_MAX_RAWDATA_QUEUE) {
        printk("f");

        data->packet_length = snl_length;
        ret = ts_read_data_raw(ftdev, data,
            SPD2010_HDP, (u8 *)tempBuf,
            &total_cnt, snl_length);

        udelay(20);
        ftdev->update = 1;
    } else {
        buffer = get_rear_queue_buff(data);
        if(buffer == NULL) goto out;
        data->packet_length = snl_length;
        ret = ts_read_data_raw(ftdev, data,
            SPD2010_HDP, (u8 *)buffer,
            &total_cnt, snl_length);

        if (ret == 1) {
            printk("*");
            put_queue(data);
        } else {
            printk(".");
        }
    }
}

    udelay(1);

while (loop_status > 0) {
    /* read hdp status */
    err = HDP_Done_Check(ftdev->client,
        &hdp_nByte, &get_status);

    if (get_status == 0x82) {
        /* Clear INT */
        loop_status = 0;
        int_clear_cmd(ftdev->client);
    } else if (get_status == 0x00) {
        if (data->queue_size ==
            SPD2010_MAX_RAWDATA_QUEUE) {
            printk("f");

            data->packet_length = hdp_nByte;

            if (hdp_nByte == 0)
            goto out;

            err = ts_read_data_raw(ftdev,
            data, SPD2010_HDP,
            (u8 *)tempBuf, &total_cnt,
            hdp_nByte);

            udelay(20);
            ftdev->update = 1;
        } else {
            buffer = get_rear_queue_buff(data);

            data->packet_length = hdp_nByte;
            err = ts_read_data_raw(ftdev,
            data, SPD2010_HDP,
            (u8 *)buffer, &total_cnt,
            hdp_nByte);

            if (err == 1) {
            printk("*");
            put_queue(data);
            } else {
            printk(".");
            }
        }
    }
}

out:
#if ESD_TIMER_ENABLE
if (ftdev->use_esd_tmr) {
    esd_checktime_init(ftdev);
    esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
    /* ssl_dbg_msg("esd timer start"); */
}
#endif

up(&ftdev->raw_data_lock);

return err;
}


static void ssl_rawdata_dump(char *buf)
{
u8 *u8Data, i=0, j=0; 
u16 drive = misc_dev->ftconfig->x_node;
u16 sense = misc_dev->ftconfig->y_node;

// char tmp_str[32] = {0};
short tmp_rawdata[SPD2010_MAX_NODE] = {0};
// memset(ssd_return_str, 0 ,sizeof(ssd_return_str));
ssl_info_msg("ssl_rawdata_dump");

u8Data = buf;
memcpy(tmp_rawdata, u8Data+ALL_HEADER_SIZE, SPD2010_MAX_NODE*2);
printk("\n    ");
for(i=0; i<drive;i++)
{
    printk("%4d ", i);
}  

printk("\n");

for (i = 0; i < sense; i++) {
    printk("[%2d] ", i);
    for (j = 0; j < drive; j++) {
    printk("%4d ", (short)(tmp_rawdata[i*drive+j]&0xFFFF)); 
    }
    printk("\n"); 
}  
}


static int ssl_read_rawdata(struct ssl_device *ftdev,
        struct spd2010_data *data, u8 *check)
{
int err = 0;
int ret = 0;
int loop_status = 1;
int total_cnt = 0;
int hdp_nByte = 0;
int get_status = 0;
int snl_status = 0;
int snl_length = 0;
u8 snl_val[4] = {0,};
char *buffer;
*check = 0x00;

memset(tempBuf, 0, 9000);

if (!ftdev || !data)
    return -EFAULT;

if (gpio_get_value(ftdev->int_pin)) {
    /*interrupt pin is high, not valid data.*/
        ssl_info_msg("read rawdata... inturrpt pin is high");
    return 0;
}

if (down_trylock(&ftdev->raw_data_lock)) {
    ssl_dbg_msg("fail to occupy sema(%s)", __func__);
    goto out;
}

#if ESD_TIMER_ENABLE
if (ftdev->use_esd_tmr) {
    /* ssl_dbg_msg("esd timer stop"); */
    esd_timer_stop(ftdev);
}
#endif

/* SnL Read */
err = SNL_Read(ftdev->client, (u8 *)snl_val);

snl_status = snl_val[0] | (snl_val[1] << 8);
snl_length = snl_val[2] | (snl_val[3] << 8);

if (snl_length > 0) {
    if (data->queue_size ==
        SPD2010_MAX_RAWDATA_QUEUE) {
        ssl_info_msg("queue is full");

        data->packet_length = hdp_nByte;
        ret = ts_read_data_raw(ftdev, data,
            SPD2010_HDP, (u8 *)tempBuf,
            &total_cnt, snl_length);

        udelay(20);
        ftdev->update = 1;
    } else {
        buffer = get_rear_queue_buff(data);
        if(buffer == NULL) 
            goto out;
        data->packet_length = snl_length;
        ret = ts_read_data_raw(ftdev, data,
            SPD2010_HDP, (u8 *)buffer,
            &total_cnt, snl_length);

        if (ret == 1) {
//            ssl_rawdata_dump((u8 *)buffer );
            put_queue(data);
        } else {
            ssl_err_msg("raw data read error");
        }
    }
}

while (loop_status > 0) {
    /* read hdp status */
    err = HDP_Done_Check(ftdev->client,
        &hdp_nByte, &get_status);

    if (get_status == 0x82) {
        /* Clear INT */
        loop_status = 0;
        int_clear_cmd(ftdev->client);
        ssl_dbg_msg("raw data read done -- clear INT");
    } else if (get_status == 0x00) {
        if (data->queue_size ==
            SPD2010_MAX_RAWDATA_QUEUE) {
            ssl_info_msg("queue is full");

            data->packet_length = hdp_nByte;

            if (hdp_nByte == 0)
            goto out;

            err = ts_read_data_raw(ftdev,
            data, SPD2010_HDP,
            (u8 *)tempBuf, &total_cnt,
            hdp_nByte);

            udelay(20);
            ftdev->update = 1;
        } else {
            buffer = get_rear_queue_buff(data);
            if(buffer == NULL) 
            goto out;
            data->packet_length = hdp_nByte;
            err = ts_read_data_raw(ftdev,
            data, SPD2010_HDP,
            (u8 *)buffer, &total_cnt,
            hdp_nByte);
            if (err == 1) {
            ssl_dbg_msg("raw data continue read --OK");
            put_queue(data);
            } else {
            ssl_err_msg("raw data continue read err ");
            }
        }
    }
}

out:
#if ESD_TIMER_ENABLE
if (ftdev->use_esd_tmr) {
    esd_checktime_init(ftdev);
    esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
    /* ssl_dbg_msg("esd timer start"); */
}
#endif
up(&ftdev->raw_data_lock);

return err;
}



#ifdef SUPPORT_KEY_BUTTON

/* send android key event to OS */
static int spd2010_send_key(struct input_dev *input, unsigned int key,
        int level)
{
    if (input == NULL)
        return -1;

    input_report_key(input, key, level);
    input_sync(input);

    return 0;
}
#if 0
static int spd2010_send_key_du(struct input_dev *input, unsigned int key)
{
    if (input == NULL)
        return -1;

    spd2010_send_key(input, key, 1);
    spd2010_send_key(input, key, 0);

    return 0;
}
#endif 

static int ssl_send_key(struct ssl_device *ftdev, u16 keydown,
    u16 keyup)
{
    int err = 0;
    int i = 0;
    u16 key = 0x00;
    struct input_dev *input = NULL;
    struct spd2010_data *data = NULL;

    data = ftdev->ftdata;
    input = ftdev->input_dev;

    ssl_dbg_msg("KEYDOWN : 0x%04x, KEYUP : 0x%04x", keydown, keyup);

    /* key down */
    key = keydown;

    for (i = 0; i < MAX_DEVICE_KEYMAP_SIZE; i++) {
        if ((key & 0x01)) {
            ssl_dbg_msg("down key = 0x%02x", m_key_map[i]);
            spd2010_send_key(input, m_key_map[i], 1);
            data->keydata |= (key << i);
        }

        key >>= 1;
    }

    /* key up */
    key = keyup;

    for (i = 0; i < MAX_DEVICE_KEYMAP_SIZE; i++) {
        if ((key & 0x01)) {
            if ((data->keydata&(key << i)) == 0)
                ssl_warn_msg("up[0x%02x] error!",
                    m_key_map[i]);
            else {
                ssl_dbg_msg("KEYUP[0x%02x]", m_key_map[i]);
                spd2010_send_key(input, m_key_map[i], 0);
                data->keydata &= ~(key << i);
            }
        }

        key >>= 1;
    }

    return err;
}

#endif	/* SUPPORT_KEY_BUTTON */

#ifdef SUPPORT_LPM
static ssize_t str_gesture_android(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct ssl_device *ftdev = i2c_get_clientdata(client);
    input_report_key(ftdev->input_dev, KEY_BACK, 1);
    input_sync(ftdev->input_dev);
input_report_key(ftdev->input_dev, KEY_BACK, 0);
    input_sync(ftdev->input_dev);
    return count;
}

static DEVICE_ATTR(gesture, S_IRUGO, NULL, str_gesture_android);


#endif	/* SUPPORT_LPM */


static int ssl_touch_down_up(int id, int xpos, int ypos,
    int width, int isdown)
{
//	ssl_dbg_msg("[%d] X=%d, Y=%d, W=%d", id, xpos, ypos, width);
    if (isdown) {
    
    // ssl_dbg_msg("[%d]down X=%d, Y=%d, W=%d", id, xpos, ypos, width);
#if defined(SUPPORT_MT_PROTOCOL_B)
        input_mt_slot(misc_dev->input_dev, id);
        input_mt_report_slot_state(misc_dev->input_dev,
            MT_TOOL_FINGER, true);
        touchscreen_report_pos(misc_dev->input_dev, &misc_dev->prop,
            xpos, ypos, true);
        input_report_abs(misc_dev->input_dev, ABS_MT_WIDTH_MAJOR,
            width);
        input_report_abs(misc_dev->input_dev, ABS_MT_PRESSURE, width);
        input_report_abs(misc_dev->input_dev, ABS_MT_TOUCH_MAJOR,
            width);
#else
        input_report_abs(misc_dev->input_dev, ABS_MT_TOUCH_MAJOR, 1);
        touchscreen_report_pos(misc_dev->input_dev, &misc_dev->prop,
            xpos, ypos, true);
        input_report_abs(misc_dev->input_dev, ABS_MT_WIDTH_MAJOR,
            width);
        input_report_abs(misc_dev->input_dev, ABS_MT_PRESSURE, width);
        input_report_abs(misc_dev->input_dev, BTN_TOUCH, 1);
        input_report_abs(misc_dev->input_dev, ABS_MT_TRACKING_ID, id);
        input_mt_sync(misc_dev->input_dev);
#endif
    } else {
    
    // ssl_dbg_msg("[%d]up X=%d, Y=%d, W=%d", id, xpos, ypos, width);
#if defined(SUPPORT_MT_PROTOCOL_B)
        input_mt_slot(misc_dev->input_dev, id);
        input_mt_report_slot_state(misc_dev->input_dev,
            MT_TOOL_FINGER, false);
#else
        input_report_key(misc_dev->input_dev, BTN_TOUCH, 0);
        input_mt_sync(misc_dev->input_dev);
#endif
    }
    return 0;
}

static int spd2010_send_axis(struct ssl_device *ftdev, ssd_data axis)
{
    struct spd2010_data *data = ftdev->ftdata;
    u8 id, w;
    u16 x, y;

    id = (axis.point.id);
    x = (((axis.point.x_y_msb & 0xf0) << 4) | axis.point.x_lsb);
    y = (((axis.point.x_y_msb & 0x0f) << 8) | axis.point.y_lsb);
    w = (axis.point.weight);

    if (w) {
        ssl_touch_down_up(id, x, y, w, 1);
        data->lastValidCnt++;
        m_up_event[id] = 1;
    } else {
        ssl_touch_down_up(id, x, y, w, 0);
        m_up_event[id] = 0;
    }
    return 0;
}

static int ssl_report_ex(struct ssl_device *ftdev)
{
    int i = 0;
    int count = 0, axisCnt = 0;
    ssd_data *points = NULL;

    //struct input_dev *input = ftdev->input_dev;

    if (!ftdev || !ftdev->ftdata)
        return -EFAULT;

    points = ftdev->ftdata->points;

    count = ftdev->ftdata->packet_length / sizeof(ssd_data);

    if (count == 0) {
        ssl_info_msg("length zero release");
        ssl_report_release(ftdev);
        return -1;
    }

    for (i = 0; i < count; i++) {
        if (points[i].point.id >= PASS_DATA_ID_AXIS_FIRST &&
            points[i].point.id <= PASS_DATA_ID_AXIS_LAST) {
            /* data ID is axis */
            spd2010_send_axis(ftdev, points[i]);
            axisCnt++;
        }
    }

    if (axisCnt > 0) {
        /* ssl_dbg_msg("report to host"); */
        input_mt_report_pointer_emulation(ftdev->input_dev, true);
        input_sync(ftdev->input_dev);
    }

    return 0;
}


static int ssl_report_release(struct ssl_device *ftdev)
{
    int i = 0;
    struct spd2010_data *data = ftdev->ftdata;

    if (!ftdev || !ftdev->ftdata)
        return -EFAULT;

    if (data->lastValidCnt <= 0)
        return 0;

    ssl_dbg_msg("Point release(%d)", data->lastValidCnt);

    for (i = 0; i < MAX_POINT_NUMBER; i++) {
        if (m_up_event[i] == 1) {
            ssl_dbg_msg("[ID:%d] UP event", i);
            ssl_touch_down_up(i, 0, 0, 0, 0);
            m_up_event[i] = 0;
        } else
            ssl_dbg_msg("[ID:%d] unknown UP event", i);
    }

    input_sync(ftdev->input_dev);

    data->lastValidCnt = 0;

    return 0;
}

static int ssl_read_points(struct ssl_device *ftdev,
        struct spd2010_data *data)
{
    int err = 0;
    int loop_status = 1;
    int limit_cnt = 6;
    int hdp_status = 0;
    int hdp_nByte = 0;
    int snl_status = 0;
    int snl_length = 0;
    u8 p_data[POINT_HEADER_Cnt + (POINT_INFO_Cnt * MAX_POINT_NUMBER)];
    int gesture_value = 0;
    u8 reg_buf[600] = {0,};
#if ESD_TIMER_ENABLE
    u16 val;
#endif
#ifdef SUPPORT_AUX
    u16 aux = 0;
#endif	/* SUPPORT_AUX */

#ifdef SUPPORT_KEY_BUTTON
    u16 keydown = 0;
    u16 keyup = 0;
#endif 
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
    struct file *src;
    mm_segment_t oldfs;
    size_t fw_size = 0, read_size = 0;
    u8 *fw_data = NULL;
#endif

    u8 snl_val[4] = {0,};
#ifdef SUPPORT_ESD_CHECKSUM
    u8 chksum_val[2] = {0,};
    u8 xor = 0x00;
    u8 sum = 0x00;
    int retry = 3;
#endif
    // ssl_dbg_msg("---ssl_read_points()----");

    if (!ftdev || !data)
        return -EFAULT;

    if (gpio_get_value(ftdev->int_pin)) {
        /*interrupt pin is high, not valid data.*/
        ssl_info_msg("TINT pin is high");
        return -EAGAIN;
    }

#if ESD_TIMER_ENABLE
    ftdev->esd_check_time = jiffies;

    if (ftdev->use_esd_tmr) {
        /*ssl_dbg_msg("esd timer stop");*/
        esd_timer_stop(ftdev);
    }
#endif

    /* SnL Read */
retry_read_snl:
#ifdef SUPPORT_ESD_CHECKSUM
    if (retry-- < 1)
        goto out_reset;

    err = SNL_Read_with_CHKSUM(ftdev->client, (u8 *)snl_val,
            (u8 *)chksum_val);

    if (err < 0) {
        ssl_dbg_msg("SnL read fail");
        goto out;
    }

    if (ftdev->state_flag > 0) {
        esd_checksum((u8 *)(snl_val), 0, 4, &xor, &sum);

        if (xor != chksum_val[1]) {
            ssl_dbg_msg("S&L CS XOR[0x%02x : 0x%02x] fail!!",
            chksum_val[1], xor);
            goto retry_read_snl;
        }

        if (sum != chksum_val[0]) {
            ssl_dbg_msg("S&L CS SUM[0x%02x : 0x%02x] fail!!",
            chksum_val[0], sum);
            goto retry_read_snl;
        }
    }
#else
//   retry_snl:
    err = SNL_Read(ftdev->client, (u8 *)snl_val);
    if (err < 0) {
        ssl_dbg_msg("SnL read fail");
        goto out;
    }
#endif

    snl_status = snl_val[0] | (snl_val[1] << 8);
    snl_length = snl_val[2] | (snl_val[3] << 8);
    // ssl_dbg_msg("Read snl_status [0x%x], snl_length [%d]", snl_status,snl_length);

    /* Check STATUS Field - BIOS status */
    if (((snl_val[1] >> 6) & 1) == 1 && snl_length == 0) {
        /* BUSY check */
        if (((snl_val[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("BIOS & BUSY clear (0x%x, 0x%x)",
            snl_val[0], snl_val[1]);

            err = init_bios_mode(ftdev);

            /* Init broken fw check timer */
            ftdev->tint_timer_work_flag = 1;
            tint_checktime_init(ftdev);
            tint_check_timer_start(SPD2010_TINT_CHK_TIMER, ftdev);
            ssl_dbg_msg(">>> tint check timer start");

            goto out;
        } else {
            ssl_dbg_msg("TIC Busy.. read SnL again..");
            goto retry_read_snl;
        }
    }

    /* Check STATUS Field - CPU status */
    if ((((snl_val[1] >> 4) & 1) == 1) &&
        (((snl_val[1] >> 5) & 1) == 1) &&
        snl_length == 0) {
        /* BUSY check */
        if (((snl_val[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("CPU mode (0x%x, 0x%x)",
            snl_val[0], snl_val[1]);
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
            err = spd2010_cpu_run();
#else
            err = init_cpu_mode(ftdev);
#endif
            if (err < 0) {
                ssl_dbg_msg("==CPU Run failed");
                goto out;
            } else {
                ssl_dbg_msg("CPU Run done");

                err = ts_read_data(ftdev->client,
                    SPD2010_GET_REGISTER, reg_buf, 600);

                if (err < 0) {
                    ssl_dbg_msg("register read fail");
                } else {
                    ftdev->ftconfig->x_node =
                        reg_buf[8] | (reg_buf[9] << 8);
                    ftdev->ftconfig->y_node =
                        reg_buf[10] | (reg_buf[11] << 8);
                    ssl_dbg_msg("SPD2010 ch count - %d / %d",
                        ftdev->ftconfig->y_node,
                        ftdev->ftconfig->x_node);

                    /* upload size setting */
                    ftdev->ftconfig->i2c_length =
                        (reg_buf[20] | (reg_buf[21] << 8));
                    ssl_dbg_msg("SPD2010 i2c upload size - %d",
                        ftdev->ftconfig->i2c_length);
                }
                mdelay(1);
                /* Read Version Information */
                ssl_get_version(ftdev->client,
                    &ftdev->fw_version);	
            }
            
#ifdef SUPPORT_ESD_CHECKSUM
            ftdev->state_flag = 1;
#endif   

#if ESD_TIMER_ENABLE
            mdelay(1);
            if (SPD2010_CHECK_ESD_TIMER == 1)
            val = 30;
            else
            val = (SPD2010_CHECK_ESD_TIMER - 1) * 60;
            err = ssl_set_esdtime(ftdev, val);
#endif
            ssl_dbg_msg("re-startup complete");
            goto out;
        } else {
            ssl_dbg_msg("CPU in busy");
            goto out;
        }
    }

#if ESD_TIMER_ENABLE
    if (ftdev->use_esd_tmr) {
        if(snl_length == 0)
        {
            ssl_dbg_msg("ESD INT ALIVE--");
#if 0
        if(first_power_on)
        {
            spd2010_reset();
            first_power_on =0;
        }
        else
#endif            
            int_clear_cmd(ftdev->client);
            err = -1;
            goto out;
        }
    }
#else 
        if(snl_length == 0)
        {
            ssl_dbg_msg("interrupt not expected with snl length ZERO");
            ssl_set_esdtime(ftdev, 0);
            int_clear_cmd(ftdev->client);
            err = -1;
            goto out;
        }
#endif

    if (snl_length > 0) {
        /* HDP Read */
#ifdef SUPPORT_ESD_CHECKSUM
        retry = 3;

retry_read_hdp:
        if (retry-- < 1)
            goto out_reset;

        data->packet_length = snl_length;
        err = ts_read_data(ftdev->client, SPD2010_HDP,
            (u8 *)(&p_data), data->packet_length);

        esd_checksum((u8 *)(p_data), POINT_HEADER_Cnt,
            snl_length, &xor, &sum);

        if (xor != p_data[POINT_HEADER_Cnt - 1]) {
            ssl_dbg_msg("HDP CS XOR[0x%02x : 0x%02x] fail!!",
            p_data[POINT_HEADER_Cnt - 1], xor);
            goto retry_read_hdp;
        }
#else
        data->packet_length = snl_length;
        err = ts_read_data(ftdev->client, SPD2010_HDP,
            (u8 *)(&p_data), data->packet_length);

        if (err < 0) {
            ssl_dbg_msg("error read point info using i2c.\n");
            goto out;
        }
#endif
        if ((snl_status & STATUS_CHECK_GESTURE)
            == STATUS_CHECK_GESTURE) {
            /* Gesture */
            gesture_value = p_data[GESTURE_BYTE_LOC] |
                (p_data[GESTURE_BYTE_LOC + 1] << 8);

            ssl_gesture_check(gesture_value);
        }
#ifdef SUPPORT_KEY_BUTTON
        else if((snl_status & STATUS_CHECK_KEY)
            == STATUS_CHECK_KEY) {
//          ssl_dbg_msg("key ID is %x\n", p_data[KEY_BYTE_LOC-1]);
            keydown = p_data[KEY_BYTE_LOC] |
                (p_data[KEY_BYTE_LOC + 1] << 8);

            keyup = p_data[KEY_BYTE_LOC+2] |
                (p_data[KEY_BYTE_LOC + 3] << 8); 
            ssl_send_key(ftdev, keydown, keyup);
        }
#endif 

        else if ((snl_status & STATUS_CHECK_AUX) ==
            STATUS_CHECK_AUX) {
            /* AUX */
            aux = p_data[AUX_BYTE_LOC] |
                (p_data[AUX_BYTE_LOC + 1] << 8);
            ssl_dbg_msg("Aux value : 0x%04x", aux);

            if (aux == AUX_BOOTUP_RESET) {
            ssl_dbg_msg("Aux bootup reset");
            ssl_report_release(ftdev);
            goto out_reset;
            } else if (aux == AUX_WDTDS_INT) {
            ssl_dbg_msg("Aux WDTDS Int");
            goto out_reset;
            } else if (aux == AUX_NEED_C1_TMC_RESET) {
            ssl_dbg_msg("Need TMC Reset");
            goto out_reset;
            } else if (aux == AUX_NEED_C2_DIC_RESET) {
            ssl_dbg_msg("Need D-IC Reset");
            } else if (aux == AUX_NEED_C3_DIC_POWER) {
            ssl_dbg_msg("Need D-IC Power ON/OFF");
            } else if (aux == AUX_NEED_C4_DSV_POWER_RESET) {
            ssl_dbg_msg("Need DSV power & reset");
            } else if (aux == AUX_ESD_DETECT) {
            ssl_dbg_msg("Aux : ESD Detected");
            if(p_data[AUX_BYTE_LOC + 4] == 0x00 && p_data[AUX_BYTE_LOC + 3] == 0xFF) 
            {
                ssl_dbg_msg("Aux:  incorrect aux status : [%d] [%d] [%d]", p_data[AUX_BYTE_LOC + 2], p_data[AUX_BYTE_LOC + 3], p_data[AUX_BYTE_LOC + 4]);
            }
            else
            {
                goto LCM_RESET_OUT;
            }
            } else if (aux == AUX_CS_ERROR) {
            ssl_dbg_msg("Aux CS error");
            ssl_report_release(ftdev);
            goto out_reset;
            }
        } else if ((snl_status >> STATUS_PT_EXIST) & 0x01) {
            /* Point information */
            memcpy(data->points, &p_data[POINT_HEADER_Cnt],
                data->packet_length);
        }
    }

    while (loop_status > 0) {
        /* read hdp_status */
        err = HDP_Done_Check(ftdev->client,
            &hdp_nByte, &hdp_status);
        if (err < 0) {
            loop_status = 0;
            ssl_dbg_msg("HDP status read fail");
            goto out;
        }

        /* Interrupt Clear */
        if (hdp_status == 0x82) {
            loop_status = 0;
            int_clear_cmd(ftdev->client);
            if(((snl_status >> STATUS_PT_EXIST) & 0x01) == 0 )
            {
            err = 0; 
            }
            goto out;
        } else if (hdp_status == 0x00) {
            /* ready upload data */
            data->packet_length = hdp_nByte;
            err = ts_read_data(ftdev->client, SPD2010_HDP,
            (u8 *)(&p_data),
            data->packet_length);

            memcpy(data->points, &p_data[POINT_HEADER_Cnt],
                hdp_nByte);

            if (err < 0) {
            loop_status = 0;
            ssl_dbg_msg(
            "error read point info using i2c.\n");
            goto out;
            }
        }

        /* delay & exception (exit loop) */
        if (limit_cnt > 0) {
            limit_cnt--;
            udelay(HDP_CHECK_DELAY);
        } else {
            ssl_dbg_msg(
            "Timeout for obtaining point information");
            loop_status = 0;
            int_clear_cmd(ftdev->client);
        }
    }

    if (ftdev->touch_mode >= AGING_RAW_DATA_MODE)
        ssl_get_rawdata_by_queue(ftdev);
out:
#if ESD_TIMER_ENABLE
    if (ftdev->use_esd_tmr && m_power_status != LPM_SUSPEND;) {
        esd_checktime_init(ftdev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
        /* ssl_info_msg("esd timer start"); */
    }
#endif	/* ESD_TIMER_ENABLE */

    return err;

    out_reset:
    ssl_err_msg("out_reset !!!");
    #ifdef HOST_IF_I2C_WITHOUT_EFLASH
    fw_size = 0;
    oldfs = 0;
    read_size =0;
    src = NULL;
    fw_data =NULL;
    oldfs = get_fs();
    set_fs(KERNEL_DS);

    src = filp_open(FW_FULL_PATH_WITH_DIRECTORY,
        O_RDONLY, S_IRUSR|S_IRGRP|S_IROTH);
    fw_size = src->f_path.dentry->d_inode->i_size;

    if (fw_size > 0) {
        fw_data = kzalloc(fw_size, GFP_KERNEL);
        read_size = vfs_read(src, (char __user *)fw_data,
            fw_size, &src->f_pos);
    } else {
        ssl_dbg_msg("Fail to open file");
    return -1;
}

spd2010_goto_bios();
    ssl_fw_update_to_sram(ftdev, fw_data, fw_size);
#else
    ssl_power_control(ftdev, POWER_RESET);
    spd2010_quick_startup(ftdev);
#endif
    return -1;

    LCM_RESET_OUT: 

#ifdef ESD_ESD_AUX_DETECT 
    need_lcm_reset = 1;
    int_clear_cmd(ftdev->client);

    if (ftdev->use_esd_tmr) {
        esd_checktime_init(ftdev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER+3, ftdev);
    }
    ssl_dbg_msg("ESD error , need LCM reset");
#endif 
        return err;

}

/* TMC initialize */
static int ssl_init_config(struct ssl_device *ftdev)
{
    int err = 0;
    u16 val = 0x0000;
    struct i2c_client *client = ftdev->client;
    struct spd2010_config *ftconfig = ftdev->ftconfig;

    ssl_dbg_msg("config setting");

    if (!client || !ftconfig) {
        ssl_dbg_msg("error : I2C client fail!!!");
        return -EINVAL;
    }

    /* mp test mode */
/* if (m_mp_total_count < 0)  */
    misc_dev->mptest_mode = MPTEST_STOP;

    m_point_skip_time = 0;

    /* touch mode */
    val = TOUCH_POINT_MODE;
    err = ts_write_data(misc_dev->client,
        SPD2010_TOUCH_MODE, (u8 *)&(val), 2);

    if (err < 0)
        ssl_dbg_msg("Fail to set TOUCH_MODE %d.", val);

    ssl_get_version(client, &ftdev->fw_version);

    err = ts_read_node(client, (u8 *)&ftconfig->x_node,
            (u8 *)&ftconfig->y_node);

    if (err < 0) {
        ssl_dbg_msg("Get node x/y failed");
        goto init_config_failed;
    }

    err = ts_read_data(client,
            SPD2010_X_RESOLUTION, (u8 *)&(ftconfig->max_x), 2);

    if (err < 0) {
        err = -EAGAIN;
        ssl_info_msg("error : read x resolution");
    }
    ssl_info_msg("X resolution : %d", ftconfig->max_x);

    err = ts_read_data(client,
            SPD2010_Y_RESOLUTION, (u8 *)&(ftconfig->max_y), 2);

    if (err < 0) {
        err = -EAGAIN;
        ssl_info_msg("error : read y resolution");
    }
    ssl_info_msg("Y resolution : %d", ftconfig->max_y);

    ftconfig->max_weight = (ftconfig->max_x * ftconfig->max_y) >> 1;

    err = ts_read_data(client,
            SPD2010_USING_POINT_NUM,
            (u8 *)&(ftconfig->using_point), 2);

    if (err < 0) {
        err = -EAGAIN;
        ssl_info_msg("error : read using point");
    }
    ssl_info_msg("using point num : %d",
        ftconfig->using_point);

#ifdef SUPPORT_TMC_I2C_LENGTH
    err = ts_read_tmc_i2c(client, &val);
    if (err < 0) {
        err = -EAGAIN;
        ssl_info_msg("error : read I2C Length");
        ftconfig->i2c_length = MAX_RAWDATA_BUFFER_SIZE;
    } else {
        ftconfig->i2c_length = val * 2;
    }
    ssl_dbg_msg("I2C Length : %d",
        ftconfig->i2c_length);
#else
    ftconfig->i2c_length = MAX_RAWDATA_BUFFER_SIZE;
#endif	/* SUPPORT_TMC_I2C_LENGTH */

#if ESD_TIMER_ENABLE
    ftdev->use_esd_tmr = 0;
    if (SPD2010_CHECK_ESD_TIMER > 0) {
        if (SPD2010_CHECK_ESD_TIMER == 1)
            val = 30;
        else
            val = (SPD2010_CHECK_ESD_TIMER - 1) * 60;

        err = ssl_set_esdtime(ftdev, val);

        if (err >= 0) {
            ftdev->use_esd_tmr = 1;
            esd_checktime_init(ftdev);
            esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
            ssl_info_msg("esd timer start");
        }

    }
#endif	/* ESD_TIMER_ENABLE */

    err = ssl_set_AFE_limit(ftdev,
        AFE_MAX_LIMIT, AFE_MIN_LIMIT);

init_config_failed:
    ftconfig->check = true;
    return err;
}


static void ssl_work(struct work_struct *work)
{
    struct ssl_device *ftdevice =
        container_of(work, struct ssl_device, work);
    int ret = 0;
    u8 check = 0x00;

    // ssl_dbg_msg("SPD2010_WORK(%d) work_procedure(%d)", ftdevice->touch_mode, ftdevice->work_procedure);

    if (ftdevice->tint_timer_work_flag) {
        ftdevice->tint_timer_work_flag = 0;
        ssl_info_msg(">>> tint check timer stop");
        tint_chk_timer_stop(ftdevice);
    }

    if (init_startup_flag == 0) {
        ssl_info_msg("startup not yet ready..");
        return;
    }

    if (ftdevice->work_procedure == TS_IN_UPGRADE) {
        ssl_info_msg("upgrade..");
        return;
    }

    if (ftdevice->mptest_mode == MPTEST_PREPARE) {
        ssl_info_msg("prepareing for mp test..");
        return;
    }

    if (down_trylock(&ftdevice->work_procedure_lock)) {
        ssl_warn_msg("fail to occupy sema");
        udelay(DELAY_FOR_SIGNAL_DELAY);
        int_clear_cmd(ftdevice->client);
        goto out;
    }

    if (ftdevice->work_procedure == TS_SET_MODE) {
        ssl_info_msg("prepare MP Test..\n");
#ifndef SUPPORT_APP_MPTEST
        ssl_read_mpdata(ftdevice,
                ftdevice->ftdata);
#endif 
        goto out;
    }

    if (ftdevice->work_procedure != TS_NO_WORK) {
        ssl_warn_msg("other process occupied..current work_procedure[%d] is not TS_NO_WORK", ftdevice->work_procedure);
        udelay(DELAY_FOR_SIGNAL_DELAY);
        int_clear_cmd(ftdevice->client);
        goto out;
    }
    // ssl_dbg_msg("SPD2010_WORK, touch mode [%d], mptest_mode [%d]", ftdevice->touch_mode, ftdevice->mptest_mode);

    ftdevice->work_procedure = TS_NORMAL_WORK;

    if (ftdevice->mptest_mode > MPTEST_STOP) {
        ssl_read_mpdata(ftdevice, ftdevice->ftdata);
} else if (ftdevice->touch_mode > TOUCH_POINT_MODE &&
            ftdevice->touch_mode < AGING_RAW_DATA_MODE) {
        ssl_read_rawdata(ftdevice, ftdevice->ftdata, &check);
    } else {
        ret = ssl_read_points(ftdevice, ftdevice->ftdata);

        if (ret > 0)
        ssl_report_ex(ftdevice);
    }

out:
    if (ftdevice->work_procedure == TS_NORMAL_WORK)
        ftdevice->work_procedure = TS_NO_WORK;

    up(&ftdevice->work_procedure_lock);
//	GTP_GPIO_AS_INT(GTP_INT_PORT);
//	ts_enable_irq();
}

#ifdef TE_TIMER_ENABLE
static irqreturn_t ssl_te_interrupt(int irq, void *devid)
{
//   struct ssl_device *ftdevice = (struct ssl_device *)devid;
    misc_dev->te_check_time = jiffies;
//   ssl_dbg_msg("\nTE interrupt in , jiffies[%lu]", ftdevice->te_check_time);
    return IRQ_HANDLED;
}
#endif 

static irqreturn_t ssl_interrupt(int irq, void *devid)
{
    struct ssl_device *ftdevice = (struct ssl_device *)devid;
#ifdef SUPPORT_LPM__
    /* This is not use more */
    if ((m_power_status & LPM_SUSPEND_DELAY) != LPM_SUSPEND_DELAY)
#endif	/* SUPPORT_LPM */
        //queue_work(ftdevice->workqueue, &ftdevice->work);
    ssl_work(&ftdevice->work);
    return IRQ_HANDLED;
}


#ifdef CONFIG_HAS_EARLYSUSPEND
/*
* In early suspend, it should set tp mode to idle.
* Then in early resume, wakeup the panel. But here must reset it.
* But there is no reset-pin in AT711.
* So here just stop the work queue, and disable response of interrupting.
*/
static void ssl_early_suspend(struct early_suspend *handler)
{

    struct ssl_device *ftdev = NULL;
    ftdev = misc_dev;
ssl_dbg_msg("ssl_early_suspend-- enterring suspend mode");
}

static void ssl_early_resume(struct early_suspend *handler)
{
    struct ssl_device *ftdev = NULL;
    ftdev = misc_dev;
ssl_dbg_msg("ssl_early_resume -- resuming suspend mode");
}
#endif	/* CONFIG_HAS_EARLYSUSPEND */

//#####################################################################


#define SSDTOUCH_WRITE					"write"
#define SSDTOUCH_READ					"read"

#define SSDTOUCH_DEBUG					"debug"
#define SSDTOUCH_RESET					"reset"
#define SSDTOUCH_UPDATE					"update"
#define SSDTOUCH_MODE					"mode"
#define SSDTOUCH_GESTURE				"gesture"
#define SSDTOUCH_VERSION				"version"
#define SSDTOUCH_INTOFF				   "INTOFF"
#define SSDTOUCH_INTON				   "INTON"
#define SSDTOUCH_STARTUP				"startup"


static ssize_t ssl_set_ssdtouch_attr(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
    char *value=NULL;
    unsigned int reg=0;
    unsigned int data=0;
unsigned int read_len=0;

    unsigned short send_reg=0;
    unsigned short send_data=0;
char tmp_data[64]={0};
    char tmp_str[64]={0};
    char hex_str1[5]={0};
    char hex_str2[5]={0};
    //short *rawdata;
    int i;

    const char *ssd_receive_buf=buf;

    if ((value=strstr(ssd_receive_buf, SSDTOUCH_WRITE)) != NULL)//write
    {
    
    ssl_dbg_msg("ssdtouch got write event------------------%s", ssd_receive_buf);
        value += strlen(SSDTOUCH_WRITE);
        if (strlen(value)<8)
        {
            sprintf(ssd_return_str, "%s error!\n",SSDTOUCH_WRITE);
            return -EFAULT;
        }
        value += strlen(" ");
        sscanf(value, "0x%x 0x%x", &reg, &data);
        send_reg = reg;
        send_data = data;
    
    ssl_dbg_msg("ssdtouch write [0x%04X]=0x%04X\n", reg, data);

        ts_write_data(misc_dev->client, send_reg, (unsigned char *)&(send_data), 2);

        memset(ssd_return_str, 0 ,sizeof(ssd_return_str));
        sprintf(ssd_return_str, "write [0x%04X]=0x%04X\n", reg, data);
    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_READ)) != NULL) //read
    {
        value += strlen(SSDTOUCH_READ);
        if (strlen(value)<4)
        {
            sprintf(ssd_return_str, "%s error!\n",SSDTOUCH_READ);
            return -EFAULT;
        }

        value += strlen(" ");
        sscanf(value, "0x%x 0x%x", &reg, &read_len );
        send_reg = reg;
    if(read_len> sizeof(tmp_str)) read_len = sizeof(tmp_str);

        ssl_dbg_msg("read reg[0x%x] read_lend [0x%x]\n", send_reg, read_len);
    ts_read_data(misc_dev->client, send_reg, (unsigned char *)tmp_data, read_len);

        memset(ssd_return_str, 0 ,sizeof(ssd_return_str));

        sprintf(ssd_return_str, "read reg[0x%x]=",send_reg);

    for(i=0;i<read_len;i++)
    {
        memset(tmp_str, 0 ,sizeof(tmp_str));
        sprintf(tmp_str, "[0x%2x]",tmp_data[i]);
        strcat(ssd_return_str, tmp_str);
    }
    
    memset(tmp_str, 0 ,sizeof(tmp_str));
    sprintf(tmp_str, "\nread reg[0x%x]=",send_reg);
    strcat(ssd_return_str, tmp_str);

    for(i=0;i<read_len;i++)
    {
        memset(tmp_str, 0 ,sizeof(tmp_str));
        sprintf(tmp_str, "[%4d]",tmp_data[i]|tmp_data[i+1]<<8);
        strcat(ssd_return_str, tmp_str);
        i=i+1;
    }
    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_UPDATE)) != NULL) //update
    {
    #if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr)
        esd_timer_stop(misc_dev);
#endif
        ts_disable_irq();
    spd2010_goto_bios();
        misc_dev->work_procedure = TS_IN_UPGRADE;
        ssl_firmware_update_byfile(misc_dev, FW_FULL_PATH_WITH_DIRECTORY);
        misc_dev->work_procedure = TS_NO_WORK;
    spd2010_startup(misc_dev);
        ts_enable_irq();

#if ESD_TIMER_ENABLE
    esd_checktime_init(misc_dev);
    esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
    ssl_dbg_msg("esd timer start");
#endif
    
        sprintf(ssd_return_str, "%s ok!\n",SSDTOUCH_UPDATE);
    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_RESET)) != NULL) //reset
    {
    spd2010_reset();
        sprintf(ssd_return_str, "%s ok!\n",SSDTOUCH_RESET);
    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_STARTUP)) != NULL) //startup
    {
        ts_disable_irq();
#ifdef HOST_IF_I2C_WITHOUT_EFLASH
    spd2010_fw_run_in_sram(misc_dev);
#else
    spd2010_startup(misc_dev);
    int_clear_cmd(misc_dev->client);
#endif 
    ssl_init(misc_dev);
    ts_enable_irq();

        sprintf(ssd_return_str, "%s is done!\n",SSDTOUCH_STARTUP);

    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_MODE)) != NULL) //mode
    {
        value += strlen(SSDTOUCH_MODE);
        if (strlen(value)<4)
        {
            sprintf(ssd_return_str, "%s error!\n",SSDTOUCH_MODE);
            return -EFAULT;
        }
        value += strlen(" ");
        sscanf(value, "0x%x", &reg);
        memset(ssd_return_str, 0 ,sizeof(ssd_return_str));
    }
    else if ((value=strstr(ssd_receive_buf, SSDTOUCH_VERSION)) != NULL) //version
    {
        memset(ssd_return_str, 0 ,sizeof(ssd_return_str));
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "################################\n");strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, " Display Version : 0x%08x\n",misc_dev->fw_version.display_version);strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "  Driver Version : %s\n",DRIVER_VRESION);strcat(ssd_return_str, tmp_str);
        hex_str1[0] = (misc_dev->fw_version.productID01&0xFF000000)>>24;
        hex_str1[1] = (misc_dev->fw_version.productID01&0x00FF0000)>>16;
        hex_str1[2] = (misc_dev->fw_version.productID01&0x0000FF00)>>8;
        hex_str1[3] = (misc_dev->fw_version.productID01&0x000000FF)>>0;
        hex_str2[0] = (misc_dev->fw_version.productID02&0xFF000000)>>24;
        hex_str2[1] = (misc_dev->fw_version.productID02&0x00FF0000)>>16;
        hex_str2[2] = (misc_dev->fw_version.productID02&0x0000FF00)>>8;
        hex_str2[3] = (misc_dev->fw_version.productID02&0x000000FF)>>0;
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "      Product ID : 0x%08x(%4s) 0x%08x(%4s)\n",misc_dev->fw_version.productID01, hex_str1, misc_dev->fw_version.productID02, hex_str2);strcat(ssd_return_str, tmp_str);
        hex_str1[0] = (misc_dev->fw_version.ICName01&0xFF000000)>>24;
        hex_str1[1] = (misc_dev->fw_version.ICName01&0x00FF0000)>>16;
        hex_str1[2] = (misc_dev->fw_version.ICName01&0x0000FF00)>>8;
        hex_str1[3] = (misc_dev->fw_version.ICName01&0x000000FF)>>0;
        hex_str2[0] = (misc_dev->fw_version.ICName02&0xFF000000)>>24;
        hex_str2[1] = (misc_dev->fw_version.ICName02&0x00FF0000)>>16;
        hex_str2[2] = (misc_dev->fw_version.ICName02&0x0000FF00)>>8;
        hex_str2[3] = (misc_dev->fw_version.ICName02&0x000000FF)>>0;
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "         IC Name : 0x%08x(%4s) 0x%08x(%4s)\n",misc_dev->fw_version.ICName01, hex_str1, misc_dev->fw_version.ICName02, hex_str2);strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "      Resolution : %d X %d\n", misc_dev->ftconfig->max_x, misc_dev->ftconfig->max_y);strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "       Node Info : %d X %d\n", misc_dev->ftconfig->x_node, misc_dev->ftconfig->y_node);strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "     Point Count : %d\n", misc_dev->ftconfig->using_point);strcat(ssd_return_str, tmp_str);
        memset(tmp_str, 0 ,sizeof(tmp_str));sprintf(tmp_str, "#################################\n");strcat(ssd_return_str, tmp_str);
    }
else if ((value=strstr(ssd_receive_buf, SSDTOUCH_DEBUG)) != NULL)
{
#if 1
    request_firmware_nowait(THIS_MODULE, true,
        FW_FULL_PATH, &misc_dev->client->dev, GFP_KERNEL,
            misc_dev, ssl_fw_update_controller);
#endif 
}
else if ((value=strstr(ssd_receive_buf, SSDTOUCH_INTOFF)) != NULL)
{
    ts_disable_irq();
    ssl_dbg_msg("ssdtouch debug irq off \n");

}
else if ((value=strstr(ssd_receive_buf, SSDTOUCH_INTON)) != NULL)
{
    ts_enable_irq();
    ssl_dbg_msg("ssdtouch debug irq on \n");
}
else if ((value=strstr(ssd_receive_buf, SSDTOUCH_GESTURE)) != NULL)
{
    value += strlen(SSDTOUCH_GESTURE);
        if (strlen(value)<4)
        {
            sprintf(ssd_return_str, "%s error!\n",SSDTOUCH_GESTURE);
            return -EFAULT;
        }

        value += strlen(" ");
        sscanf(value, "%d", &reg);

    ssl_dbg_msg("ssdtouch gesture test key[%d] \n", reg );
    
    input_report_key(misc_dev->input_dev, reg, 1);
    input_sync(misc_dev->input_dev);
    input_report_key(misc_dev->input_dev, reg, 0);
    input_sync(misc_dev->input_dev);
}
return 1;
}

static ssize_t ssl_get_ssdtouch_attr(struct device *dev, struct device_attribute *attr, char *buf)
{
    return snprintf(buf, PAGE_SIZE, "%s\n", ssd_return_str);
}
static DEVICE_ATTR(ssdtouch, 0660, ssl_get_ssdtouch_attr, ssl_set_ssdtouch_attr);

//#####################################################################

static struct attribute *str_attrs[] = {
    &dev_attr_version.attr,
#ifdef SUPPORT_LPM
    &dev_attr_gesture.attr,
#endif	/* SUPPORT_LPM */
    &dev_attr_ssdtouch.attr,
    &dev_attr_touchmode.attr,
    &dev_attr_mptest.attr,
    &dev_attr_esdtime.attr,
    &dev_attr_fail_reason.attr,
    &dev_attr_rawdata.attr,
    NULL,
};

static const struct attribute_group str_attr_group = {
    .attrs = str_attrs,
};

static int wait_int_to_low(struct ssl_device *ftdev,
    int retry_cnt)
{
    int err = 0;
    int retry = retry_cnt;

    /* waiting for TINT to low state */
    if (ftdev != NULL) {
        err = int_pin_check(ftdev, retry * 2);

        if (err != -1) {
            ssl_dbg_msg("TINT to low state");
            return 0;
        } else {
            /* timeover */
            ssl_err_msg("TINT to low state error!!!");
            return 1;
        }
    }
return 1; 
}

static int init_bios_mode(struct ssl_device *ftdev)
{
    int err = 0;
    u8 send_cmd[2] = {0,};

    /* Clear Int */
    int_clear_cmd(ftdev->client);

    mdelay(1);

    /* CPU Start command */
    send_cmd[0] = 0x01;
    send_cmd[1] = 0x00;
    err = ts_write_data(ftdev->client,
            SPD2010_RUN_CPU, send_cmd, 2);

    /* waiting for TINT to low state */
#if 0
    if (misc_dev != NULL) {
        retry = 200;
        err = int_pin_check(misc_dev, retry * 2);

        if (err != -1) {
            ssl_dbg_msg("TINT to low state");
            return 0;
        }
    }
#endif

    return 1;
}

static int init_cpu_mode(struct ssl_device *ftdev)
{
    int err = 0;
    u8 send_cmd[2] = {0,};

    ssl_dbg_msg("init_cpu_mode behavior");

    mdelay(2);

    send_cmd[0] = 0x00;
    send_cmd[1] = 0x00;
    err = ts_write_data(ftdev->client,
        SPD2010_TOUCH_MODE, send_cmd, 2);

    if (err < 0) {
        ssl_dbg_msg("touch mode set 0 fail");
        return 0;
    }

    mdelay(1);

    ssl_dbg_msg("sw cmd send");
    err = ts_write_data(ftdev->client,
        SPD2010_SW_COMMAND, send_cmd, 2);

    if (err < 0) {
        ssl_dbg_msg("sw command send fail");
        return 0;
    }

    /* Clear Int */
    int_clear_cmd(ftdev->client);

    return 1;
}

static int spd2010_quick_startup(struct ssl_device *ftdev)
{
    int err = 0;
    int retry_cnt = 2;
    u8 TIC_Status[4] = {0xff, 0xff, 0xff, 0xff};
    u8 BIOS_Status[2] = {0xff, 0xff};

    struct i2c_client *client = ftdev->client;

RETRY:
    ssl_dbg_msg("==enter quick startup function");

    err = ts_read_data(client,
        SPD2010_GET_STATUS, TIC_Status, 4);
    ssl_dbg_msg("Read status0:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    }
    /*
    * 4bit : TINT Low
    * 5bit : TIC_IN_CPU
    * 6bit : TIC_IN_BIOS
    * 7bit : TIC_BUSY
    */
    if (((TIC_Status[1] >> 6) & 1) == 1) {
        /* BUSY check */
        if (((TIC_Status[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("BIOS & BUSY clear (0x%x, 0x%x)",
            TIC_Status[0], TIC_Status[1]);

            err = init_bios_mode(ftdev);
            if (err < 1) {
                mdelay(1);
                goto RETRY;
            }
        } else {
            if (retry_cnt-- > 0) {
                msleep(50);
                goto RETRY;
            }
        }
    }
else if(((TIC_Status[1] >> 3) & 1) == 1) //auto bootmode?
{
    ssl_dbg_msg("SPD2010 in auto bootup mode");
    return 0;
}

    err = wait_int_to_low(ftdev, 1000);
    if (err) {
        ssl_power_control(ftdev, POWER_RESET);
        goto RETRY;
    }

    err = ts_read_data(client,
        SPD2010_GET_STATUS, TIC_Status, 4);
    ssl_dbg_msg("Read status1:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    }

    if ((((TIC_Status[1] >> 4) & 1) == 1) &&
        (((TIC_Status[1] >> 5) & 1) == 1)) {
        /* BUSY check */
        if (((TIC_Status[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("CPU mode (0x%x, 0x%x)",
                TIC_Status[0], TIC_Status[1]);

            err = init_cpu_mode(ftdev);

            if (err < 1) {
                ssl_dbg_msg("CPU mode initialize failed");
                return -1;
            }
            /* end of CPU Start Up flow */
        } else {
            if (retry_cnt-- > 0) {
                msleep(50);
                goto RETRY;
            }
        }
    } else {
        err = ts_read_data(client,
            SPD2010_BIOS_STATUS, BIOS_Status, 2);
    ssl_dbg_msg("Read status3:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

        if (err >= 0) {
            ssl_dbg_msg("BIOS Status : (0x%x, 0x%x)",
                BIOS_Status[0], BIOS_Status[1]);
        } else {
            ssl_dbg_msg("BIOS Status read fail");
            return err;
        }

        if (retry_cnt-- > 0) {
            msleep(50);
            goto RETRY;
        }

        return -1;
    }
    return err;
}

static int spd2010_startup(struct ssl_device *ftdev)
{
    int err = 0;
    int retry_cnt = 2;
u8 force_upgrade =1; 
    u8 TIC_Status[4] = {0xff, 0xff, 0xff, 0xff};
    u8 BIOS_Status[2] = {0xff, 0xff};
    u8 reg_buf[50] = {0,};

    struct i2c_client *client = ftdev->client;

RETRY:
    ssl_dbg_msg("==enter startup function");

    err = ts_read_data(client,
        SPD2010_GET_STATUS, TIC_Status, 4);
    ssl_dbg_msg("Read status0:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    }

    /*
    * 4bit : TINT Low
    * 5bit : TIC_IN_CPU
    * 6bit : TIC_IN_BIOS
    * 7bit : TIC_BUSY
    */
    if (((TIC_Status[1] >> 6) & 1) == 1) {
        /* BUSY check */
        if (((TIC_Status[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("BIOS & BUSY clear (0x%x, 0x%x)",
            TIC_Status[0], TIC_Status[1]);

            err = init_bios_mode(ftdev);
            if (err < 1) {
                mdelay(1);
                goto RETRY;
            }
        } else {
            if (retry_cnt-- > 0) {
                msleep(50);
                goto RETRY;
            }
        }
    }
else if(ssl_get_version(ftdev->client, &ftdev->fw_version)>0 
            && (((TIC_Status[1] >> 3) & 1) == 1) )  //auto bootmode?
{
    ssl_dbg_msg("SPD2010 in auto bootup mode, read version OK,");
    goto readconfig;
}

    err = wait_int_to_low(ftdev, 1000);
    if (err && force_upgrade ==1 ) {
        /* If TINT does not change to low within a certain period of time after sending
        * the cpu start command, it is judged that there is a problem with the TMC's fw.
        * So, proceed with firmware forced download
        */
        ssl_power_control(ftdev, POWER_RESET);
    force_upgrade = 0;
#ifndef DISABLE_FW_UPGRADE
    if (ftdev->work_procedure != TS_ESD_TIMER_WORK)
    {
        ssl_dbg_msg("force FW upgrade due to abnormal INT");
        ssl_fw_force_update(ftdev);
        ssl_power_control(ftdev, POWER_RESET);
    }
#endif 
        goto RETRY;
    }

    err = ts_read_data(client,
        SPD2010_GET_STATUS, TIC_Status, 4);
    ssl_dbg_msg("Read status1:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    }

    if ((((TIC_Status[1] >> 4) & 1) == 1) &&
        (((TIC_Status[1] >> 5) & 1) == 1)) {
        /* BUSY check */
        if (((TIC_Status[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("CPU mode (0x%x, 0x%x)",
                TIC_Status[0], TIC_Status[1]);

            err = init_cpu_mode(ftdev);

            if (err < 1) {
                ssl_dbg_msg("CPU mode initialize failed");
                return -1;
            }

            /* end of CPU Start Up flow */
readconfig: 
        mdelay(1);

            err = ts_read_data(client,
                SPD2010_GET_REGISTER, reg_buf, 30);
        ssl_dbg_msg("Read status2:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

            if (err < 0) {
                ssl_dbg_msg("register read fail");
            } else {
                ftdev->ftconfig->x_node =
                    reg_buf[8] | (reg_buf[9] << 8);
                ftdev->ftconfig->y_node =
                    reg_buf[10] | (reg_buf[11] << 8);
                ssl_dbg_msg("SPD2010 ch count - %d / %d",
                    ftdev->ftconfig->y_node,
                    ftdev->ftconfig->x_node);

                /* upload size setting */
                ftdev->ftconfig->i2c_length =
                    (reg_buf[20] | (reg_buf[21] << 8));
                ssl_dbg_msg("SPD2010 i2c upload size - %d",
                    ftdev->ftconfig->i2c_length);
            }
            init_startup_flag = 1;
#ifdef SUPPORT_ESD_CHECKSUM
            ftdev->state_flag = 1;
#endif
        } else {
            if (retry_cnt-- > 0) {
                msleep(50);
                goto RETRY;
            }
        }
    } else {
        ssl_dbg_msg("SPD2010 doesn't ready (0x%x, 0x%x)",
            TIC_Status[0], TIC_Status[1]);

        err = ts_read_data(client,
            SPD2010_BIOS_STATUS, BIOS_Status, 2);
    ssl_dbg_msg("Read status3:[%2x][%2x][%2x][%2x]", TIC_Status[0],TIC_Status[1],TIC_Status[2], TIC_Status[3]);

        if (err >= 0) {
            ssl_dbg_msg("BIOS Status : (0x%x, 0x%x)",
                BIOS_Status[0], BIOS_Status[1]);
        } else {
            ssl_dbg_msg("BIOS Status read fail");
            return err;
        }

        if (retry_cnt-- > 0) {
            msleep(50);
            goto RETRY;
        }

        return -1;
    }

    return err;
}

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
int spd2010_startup_sram(struct ssl_device *ftdev,
    const u8 *fw_data, size_t data_size)
{
    int err = 0;
    int retry_cnt = 20;
    u8 TIC_Status[4] = {0xff, 0xff, 0xff, 0xff};
    char *fw_name = FW_FULL_PATH;

    struct i2c_client *client = ftdev->client;

RETRY:
    ssl_dbg_msg("==enter the spd2010_startup function");

    err = ts_read_data(client,
        SPD2010_GET_STATUS, TIC_Status, 4);

    if (err < 0) {
        ssl_dbg_msg("status read fail");
        return err;
    }

    /*
    * 4bit : TINT Low
    * 5bit : TIC_IN_CPU
    * 6bit : TIC_IN_BIOS
    * 7bit : TIC_BUSY
    */
    if (((TIC_Status[1] >> 6) & 1) == 1) {
        /* BUSY check */
        if (((TIC_Status[1] >> 7) & 1) == 0) {
            ssl_dbg_msg("BIOS & BUSY clear (0x%x, 0x%x)",
            TIC_Status[0], TIC_Status[1]);

            int_clear_cmd(ftdev->client);

            mdelay(1);

            /* Enable CPU PM Access */
            err = SE_GAMMA_LL_WRITE_IC_REG_BIOS(client,
                    ENABLE_CPU_PM_ACCESS, 0x01);

            if (err < 0) {
                ssl_dbg_msg("Enabme cpu pm access fail");
                return err;
            }

            mdelay(1);

            /* FW Download to SRAM */
            ssl_dbg_msg("NAME : %s", fw_name);

            err = ssl_firmware_update_sram_bin(client, fw_data, data_size);

            if (err > 0) {
                ssl_dbg_msg("firmware update by file failed");
                return -1;
            } else {
                ssl_dbg_msg("=== firmware update by file succeed ===");
            }
            mdelay(2);

        } else {
            ssl_dbg_msg("TIC in busy...");

            if (retry_cnt-- > 0) {
                mdelay(1);
                goto RETRY;
            } else {
                ssl_dbg_msg("TIC initialize fail");
                return -1;
            }
        }
    } else {
        ssl_dbg_msg("TIC fails to enter BIOS");

        if (retry_cnt-- > 0) {
            mdelay(1);
            goto RETRY;
        } else {
            ssl_dbg_msg("TIC initialize fail");
            return -1;
        }
    }

    return err;
}
#else

#define SSL_BOOT_RETRY_DELAY	msecs_to_jiffies(500)
#define SSL_BOOT_MAX_TRIES	120

static int ssl_boot_sequence(struct ssl_device *ftdev);

static void ssl_boot_work(struct work_struct *work)
{
    struct ssl_device *ftdev =
        container_of(to_delayed_work(work), struct ssl_device, boot_work);
    struct input_dev *input = ftdev->input_dev;
    int err;

    disable_irq(ftdev->irq);
    down(&ftdev->work_procedure_lock);
    err = ssl_boot_sequence(ftdev);
    if (err >= 0)
        err = ssl_init(ftdev);
    ftdev->work_procedure = TS_NO_WORK;
    up(&ftdev->work_procedure_lock);
    enable_irq(ftdev->irq);

    if (err < 0) {
        if (++ftdev->boot_tries < SSL_BOOT_MAX_TRIES)
            schedule_delayed_work(&ftdev->boot_work, SSL_BOOT_RETRY_DELAY);
        else
            ssl_err_msg("controller did not start, giving up");
        return;
    }

    if (!ftdev->ts_parsed) {
        input_abs_set_max(input, ABS_MT_POSITION_X, ftdev->ftconfig->max_x);
        input_abs_set_max(input, ABS_MT_POSITION_Y, ftdev->ftconfig->max_y);
        input_abs_set_max(input, ABS_MT_PRESSURE, ftdev->ftconfig->max_weight);
        /*
         * ABS_X/ABS_Y/ABS_PRESSURE were mirrored from the ABS_MT_* axes at
         * register time (INPUT_MT_DIRECT), when the controller had not yet
         * reported its resolution (max was 0). Update them now so libinput
         * does not reject the device for min == max on ABS_X / ABS_PRESSURE.
         */
        input_abs_set_max(input, ABS_X, ftdev->ftconfig->max_x);
        input_abs_set_max(input, ABS_Y, ftdev->ftconfig->max_y);
        input_abs_set_max(input, ABS_PRESSURE, ftdev->ftconfig->max_weight);
        /*
         * Panel is mounted rotated 270° (Slint SLINT_KMS_ROTATION=270).
         * Parse touchscreen-swapped-x-y / -inverted-* from DT; with the MT
         * ranges now valid this also swaps ABS_MT_POSITION_X/Y. Reports then
         * go through touchscreen_report_pos(). Once only: a second parse
         * would swap the ranges back.
         */
        touchscreen_parse_properties(input, true, &ftdev->prop);
        ftdev->ts_parsed = true;
        ssl_info_msg("controller started after %d retries (%dx%d)",
                     ftdev->boot_tries + 1, ftdev->ftconfig->max_x,
                     ftdev->ftconfig->max_y);
    }
}

static int ssl_boot_sequence(struct ssl_device *ftdev)
{
    int err = 0;

    ftdev->work_procedure = TS_IN_INITIALIZE;

    err = ssl_power_control(ftdev, POWER_ON_SEQUENCE);

    if (err < 0) {
        ssl_warn_msg("Reset Fail!!");
        goto out;
    }

    /* set flag */
    ftdev->boot_flag = 0x00;
    ftdev->checksum_flag = 0x00;
#ifdef SUPPORT_ESD_CHECKSUM
    ftdev->state_flag = 0;
#endif

err = spd2010_startup(ftdev);
    if (err < 0) {
        ssl_warn_msg("==spd2010_startup fail");
        goto out;
    }

out:
    if (ftdev->boot_flag != 0x00 || ftdev->checksum_flag != 0x00)
        return 0;

    return err;
}

#endif 

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
int ssl_fw_update_to_sram(struct ssl_device *ftdev,
    const u8 *fw_data, size_t data_size)
{
    int err = 0;

    err = spd2010_startup_sram(misc_dev, fw_data, data_size);
    if (err < 0) {
        ssl_dbg_msg("spd2010_startup sram fail");
        return -1;
    } else {
        /* Disable CPU PM Access */
        ssl_dbg_msg("Disable CPU PM Access");
        err = SE_GAMMA_LL_WRITE_IC_REG_BIOS(misc_dev->client,
            ENABLE_CPU_PM_ACCESS, 0x0);

        if (err < 0) {
            ssl_dbg_msg("Enable cpu pm access fail");
            return err;
        }

        msleep(1);

        /* CPU Start with SRAM CMD */
        ssl_dbg_msg("CPU Start with SRAM CMD");
        i2c_write_bios_cmd(misc_dev->client, 0x0004, 0x0002);

        msleep(1);

        err = spd2010_cpu_run();
        if (err < 0) {
            ssl_dbg_msg("==CPU Run failed");
            return -1;
        } else {
            ssl_dbg_msg("CPU Run done");
            init_startup_flag = 1;
        }
    }
    return 0;
}

static void spd2010_sram_startup_function(struct work_struct *work)
{
int err = -1;
if(misc_dev != NULL) 
{
    err = request_firmware_nowait(THIS_MODULE, true,
        FW_FULL_PATH, &misc_dev->client->dev, GFP_KERNEL,
        misc_dev, ssl_fw_update_controller);
}
if (err)
    ssl_dbg_msg("failed to schedule firmware update\n");
}
#endif

static void ssl_fw_update_by_header(void)
{
    int err = 0;
    ssl_dbg_msg("Pre update by header start >>>>> ");
#ifdef DISABLE_FW_UPGRADE
    ssl_dbg_msg("firmware upgrade is disabled");
    return;
#endif 
    if ( misc_dev == NULL) {
        ssl_err_msg("misc_dev is null "); 
        return;
        }
    if (down_trylock(&misc_dev->work_procedure_lock)) {
        ssl_err_msg("fail to occupy sema in header update");
        return;
        }
        ts_disable_irq();
    if (misc_dev->work_procedure != TS_NO_WORK) {
        ssl_err_msg("other process occupied..work_procedure is [%d]", misc_dev->work_procedure );
        goto Header_update_out;
        }

#if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr)
        esd_timer_stop(misc_dev);
#endif

    misc_dev->work_procedure = TS_IN_UPGRADE;
    ssl_get_version(misc_dev->client, &misc_dev->fw_version);
    
    ssl_dbg_msg("Going to update using Header file");
    err = ssl_firmware_pre_boot_up_check_head(misc_dev);
    ssl_dbg_msg("Pre update using Header file end");

    if (err > 0) {
        ssl_dbg_msg("F/W updated. initialize sequence");
        spd2010_startup(misc_dev);
    }

Header_update_out:

#if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr) {
        esd_checktime_init(misc_dev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
    }
#endif
    misc_dev->work_procedure = TS_NO_WORK;
    up(&misc_dev->work_procedure_lock);
    ts_enable_irq();
    return;
}



static void ssl_fw_update_controller(const struct firmware *fw,
        void *context)
{
    struct ssl_device *dev = context;
    int err = 0;
#if ESD_TIMER_ENABLE
    int val = 0;
#endif

    ssl_dbg_msg("Pre update start >>>>> ");

#ifdef DISABLE_FW_UPGRADE
ssl_dbg_msg("firmware upgrade is disabled");
return;
#endif 


    if (dev != NULL && misc_dev != NULL) {
    
    if (down_trylock(&dev->work_procedure_lock)) {
        ssl_err_msg("fail to occupy sema in fw update controller"); 
        return;
    }

        if (dev->work_procedure != TS_NO_WORK) {
            ssl_err_msg("other process occupied..work_procedure is [%d]", dev->work_procedure );
            goto out;
        }

    
#if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr)
        esd_timer_stop(misc_dev);
#endif

        dev->work_procedure = TS_IN_UPGRADE;

    ssl_get_version(dev->client, &dev->fw_version);
    
    ts_disable_irq();

#ifdef HOST_IF_I2C_WITHOUT_EFLASH
        if (!fw) {
            ssl_dbg_msg("FW file is invalid");
            goto out;
        } else {
            /* FW download and Startup */
            err = ssl_power_control(misc_dev, POWER_ON_SEQUENCE);

            if (err < 0) {
                ssl_dbg_msg("==Reset Fail!!");
                goto out;
            } else {
                ssl_dbg_msg("==Reset okay");
            }

            /* set flag */
            misc_dev->boot_flag = 0x00;
            misc_dev->checksum_flag = 0x00;
#ifdef SUPPORT_ESD_CHECKSUM
            misc_dev->state_flag = 0;
#endif

            ssl_dbg_msg("update using bin file");
            err = ssl_fw_update_to_sram(misc_dev, fw->data, fw->size);

            release_firmware(fw);
        ssl_init(dev);
#if ESD_TIMER_ENABLE
            misc_dev->use_esd_tmr = 0;
            if (SPD2010_CHECK_ESD_TIMER > 0) {
                if (SPD2010_CHECK_ESD_TIMER == 1)
                    val = 30;
                else
                    val = (SPD2010_CHECK_ESD_TIMER - 1) * 60;

                err = ssl_set_esdtime(misc_dev, val);

                if (err >= 0) {
                    misc_dev->use_esd_tmr = 1;
                    esd_checktime_init(misc_dev);
                    esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
                    ssl_dbg_msg("esd timer start");
                }
            }
#endif
        }
#else
        if (!fw) {
            ssl_dbg_msg("Going to update using Header file");
            err = ssl_firmware_pre_boot_up_check_head(dev);
            ssl_dbg_msg("Pre update using Header file end");
        } else {
            ssl_dbg_msg("update using bin file");
            err = ssl_firmware_pre_boot_up_check_bin(dev,
                fw->data, fw->size);
            ssl_dbg_msg("size : %zu Pre update end", fw->size);
            release_firmware(fw);
        }

        if (err > 0) {
            ssl_dbg_msg("F/W updated. initialize sequence");
        spd2010_startup(dev);
        }
#endif

        ts_enable_irq();
#if ESD_TIMER_ENABLE
    val = 0;
        esd_checktime_init(dev);
#endif
out:
#if ESD_TIMER_ENABLE
    if (misc_dev->use_esd_tmr) {
        esd_checktime_init(misc_dev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, misc_dev);
    }
#endif
    dev->work_procedure = TS_NO_WORK;
    up(&dev->work_procedure_lock);
} else {
    ssl_dbg_msg("ssl device is NULL");
}
}

static int ssl_probe(struct i2c_client *client)
{
    struct ssl_device *ftdev = NULL;
    struct input_dev *input = NULL;
    struct spd2010_data *ftdata = NULL;
    struct spd2010_config *ftconfig = NULL;
    struct workqueue_struct *wq = NULL;

    const char *phys;
    struct device *dev= &client->dev;
    struct device_node *np = dev->of_node;
    // 通过 GPIO 子系统获取中断号
    struct gpio_desc *irq_gpiod;

#if !defined HOST_IF_I2C_WITHOUT_EFLASH && !defined FW_UPDATE_BY_HEADER_ONLY
const char *fw_name = FW_FULL_PATH;
#endif 

    int err = 0;
#ifdef SUPPORT_KEY_BUTTON
    int i = 0;
#endif /* SUPPORT_KEY_BUTTON */

    ssl_dbg_msg("#### TOUCH DRIVER PROBE 1- SPD2010 ####");
    SSL_TIME("s");

    if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA)) {
        ssl_err_msg("I2C check functionality failed.");
        goto i2c_check_failed;
    }

    ftdev = (struct ssl_device *)kzalloc(sizeof(struct ssl_device), GFP_KERNEL);

    if (!ftdev) {
        ssl_warn_msg("Create spd2010 device failed");
        err = -ENOMEM;
        goto create_ssl_device_failed;
    }

    ftdata = (struct spd2010_data *)kzalloc(sizeof(struct spd2010_data), GFP_KERNEL);

    if (!ftdata) {
        ssl_warn_msg("Create spd2010 data failed");
        err = -ENOMEM;
        goto create_data_failed;
    }
    /* initial rawdata queue */
    ftdata->queue_front = 0;
    ftdata->queue_rear = 0;
#ifdef SUPPORT_KEY_BUTTON
    ftdata->keydata = 0x00;
#endif	/* SUPPORT_KEY_BUTTON */

    ftconfig = (struct spd2010_config *)kzalloc(sizeof(struct spd2010_config), GFP_KERNEL);

    if (!ftconfig) {
        ssl_warn_msg("Create spd2010 config failed");
        err = -ENOMEM;
        goto create_config_failed;
    }

    wq = create_singlethread_workqueue("spd2010_touch");

    if (!wq) {
        ssl_warn_msg("Create workqueue failed");
        goto create_workqueue_failed;
    }

    ftdev->touch_mode = TOUCH_POINT_MODE;
    misc_dev = ftdev;

    ftdev->workqueue = wq;
    ftdev->client = client;
    ftdev->ftconfig = ftconfig;
    ftdev->ftdata = ftdata;

    ftdev->reset_pin = of_get_named_gpio(np, "reset-gpios", 0);
    
    ftdev->int_pin = of_get_named_gpio(np, "interrupt-gpios", 0);
//    ftdev->irq = client->irq = ftdev->int_pin;

    irq_gpiod = devm_gpiod_get(dev, "interrupt", GPIOD_IN);
    if (IS_ERR(irq_gpiod)) {
        ssl_err_msg("Failed to get interrupt GPIO\n");
        goto create_workqueue_failed;
    }

    // 将 GPIO 转换为中断号
    ftdev->irq = client->irq = gpiod_to_irq(irq_gpiod);
    if (ftdev->irq < 0) {
        ssl_err_msg( "Failed to convert GPIO to IRQ: %d\n", ftdev->irq);
        goto create_workqueue_failed;
    }

    /* for I2C function */
    ftdev->i2c_func.ts_read_data = ts_read_data;
    ftdev->i2c_func.ts_read_data_ex = ts_read_data_ex;
    ftdev->i2c_func.ts_write_data = ts_write_data;

#ifdef CONFIG_HAS_EARLYSUSPEND
    ftdev->es.level = 50;
    ftdev->es.resume = ssl_early_resume;
    ftdev->es.suspend = ssl_early_suspend;
    register_early_suspend(&ftdev->es);
#endif	/* CONFIG_HAS_EARLYSUSPEND */

    i2c_set_clientdata(client, ftdev);

    INIT_WORK(&ftdev->work, ssl_work);

ssl_hw_init();

#ifdef SUPPORT_APP_MPTEST
    ftdev->mptest_need_lpm = 0;
#endif  	
    ssl_dbg_msg("#### TOUCH DRIVER PROBE 2 ####");

    /* esd timer */
#if ESD_TIMER_ENABLE
    INIT_WORK(&ftdev->tmr_work, touch_esd_tmr_work);
    ftdev->tmr_workqueue =
        create_singlethread_workqueue("tmr_workqueue");

    if (!ftdev->tmr_workqueue) {
        ssl_info_msg(
            "unabled to create esd tmr work queue");
        goto init_config_failed;
    } else {
        ssl_dbg_msg(
            "==create esd timer work queue succeed");
    }
#endif	/* ESD_TIMER_ENABLE */

    /* TE timer */
#ifdef TE_TIMER_ENABLE
    INIT_WORK(&ftdev->te_tmr_work, touch_te_tmr_work);
    ftdev->te_tmr_workqueue =
        create_singlethread_workqueue("te_tmr_workqueue");

    if (!ftdev->te_tmr_workqueue) {
        ssl_err_msg("unabled to create TE tmr work queue");
        goto init_config_failed;
    } else {
        ssl_dbg_msg("==create TE timer work queue succeed");
    }
#endif

    INIT_WORK(&ftdev->tint_check_tmr_work, tint_check_tmr_work);
    ftdev->tint_check_tmr_workqueue =
        create_singlethread_workqueue("tint_check_tmr_workqueue");

    if (!ftdev->tint_check_tmr_workqueue) {
        ssl_info_msg(
            "unabled to create chksum tmr work queue");
        goto init_config_failed;
    } else {
        ssl_dbg_msg(
            "==create abnormal INT check timer work queue succeed");
    }

#ifndef HOST_IF_I2C_WITHOUT_EFLASH
    INIT_DELAYED_WORK(&ftdev->boot_work, ssl_boot_work);
    if (ssl_boot_sequence(ftdev) < 0) {
        /*
         * The touch side of the SPD2010 only answers once the panel
         * driver has reset and initialised the chip, in the display's
         * first modeset, later in boot. Register the input device now,
         * so it keeps its place, and retry the boot from a work item.
         */
        ssl_info_msg("controller not answering yet, will retry");
        ftdev->boot_pending = true;
    } else if (ssl_init(ftdev) < 0) {
        ssl_err_msg("#### ssl_init failed #####");
    }
#else 
    INIT_DELAYED_WORK(&spd2010_sram_startup_work, spd2010_sram_startup_function);
    spd2010_sram_startup_workqueue = create_workqueue("spd2010_sram_startup");
    queue_delayed_work(spd2010_sram_startup_workqueue, &spd2010_sram_startup_work, msecs_to_jiffies(10000));
#endif 

    ssl_dbg_msg("#### TOUCH DRIVER PROBE - register input device####");

    input = input_allocate_device();
    if (!input) {
        ssl_warn_msg("Create input device failed");
        err = -ENOMEM;
        goto create_input_failed;
    }
    ftdev->input_dev = input;
    /*
     * Parent the input device to the I2C client. GL's driver left it
     * unparented (showed up under /devices/virtual/input), which made
     * input->dev.parent NULL; touchscreen_parse_properties() dereferences
     * that parent to read the DT node and would oops. This also lets it
     * find touchscreen-swapped-x-y / -inverted-* on the controller node.
     */
    input->dev.parent = dev;
    /* GL's driver pointed phys at a buffer on probe's stack */
    phys = devm_kasprintf(dev, GFP_KERNEL, "%s/input1", dev_name(dev));
    if (!phys) {
        input_free_device(input);
        err = -ENOMEM;
        goto create_input_failed;
    }
    misc_dev->input_dev->name = SPD2010_NAME;
    misc_dev->input_dev->phys = phys;
    misc_dev->input_dev->id.bustype = BUS_I2C;
    misc_dev->input_dev->evbit[0] = BIT_MASK(EV_KEY) | BIT_MASK(EV_ABS);
    __set_bit(INPUT_PROP_DIRECT, misc_dev->input_dev->propbit);

    input_set_abs_params(misc_dev->input_dev, ABS_MT_POSITION_X, 0,
            ftdev->ftconfig->max_x, 0, 0);
    input_set_abs_params(misc_dev->input_dev, ABS_MT_POSITION_Y, 0,
            ftdev->ftconfig->max_y, 0, 0);
    input_set_abs_params(misc_dev->input_dev, ABS_MT_PRESSURE, 0,
            ftdev->ftconfig->max_weight, 0, 0);
    input_set_abs_params(misc_dev->input_dev, ABS_MT_TRACKING_ID, 0, 10, 0, 0);
    input_set_abs_params(misc_dev->input_dev, ABS_MT_WIDTH_MAJOR, 0, 100, 0, 0);
    input_set_abs_params(misc_dev->input_dev, ABS_MT_TOUCH_MAJOR, 0, 100, 0, 0);
    ssl_dbg_msg("max_weight : %d", ftdev->ftconfig->max_weight);

#if (LINUX_VERSION_CODE > KERNEL_VERSION(3, 7, 0))
    /*
     * INPUT_MT_DIRECT: advertise BTN_TOUCH and mirror the ABS_MT_POSITION_X/Y
     * ranges onto ABS_X/ABS_Y so userspace (udev/libinput) classifies this as
     * a touchscreen. The real resolution is applied post-boot once the
     * controller has reported it (see ssl_boot_work()).
     */
    input_mt_init_slots(misc_dev->input_dev, MAX_POINT_NUMBER, INPUT_MT_DIRECT);
#else
    input_mt_init_slots(misc_dev->input_dev, MAX_POINT_NUMBER);
#endif

    err = input_register_device(misc_dev->input_dev);
    if (err) {
        ssl_err_msg("Error %d registering input device", err);
        input_free_device(misc_dev->input_dev);
        goto create_input_failed;
    }

    ssl_dbg_msg("#### TOUCH DRIVER PROBE 3 ####");
    sema_init(&ftdev->work_procedure_lock, 1);
    device_enable_async_suspend(&client->dev);

    err = request_threaded_irq(ftdev->irq, NULL,
            ssl_interrupt,
#if LINUX_VERSION_CODE < KERNEL_VERSION(4,1,0)
        IRQF_DISABLED | IRQF_ONESHOT | IRQF_TRIGGER_FALLING,
#else
        IRQF_ONESHOT | IRQF_TRIGGER_FALLING,
#endif
            SPD2010_NAME, ftdev);
    if (err) {
        ssl_warn_msg("%d %d",ftdev->irq, client->irq);
        ssl_warn_msg("Irq request failed");
        goto irq_request_failed;
    }

#ifdef TE_TIMER_ENABLE
    //GPIO init for TE pin & int registration , set interrupt pin 
    // mt_set_gpio_mode(); 
    //mt_set_gpio_dir();  
    //mt_eint_registration(CUST_TE_TOUCH_PANEL_NUM, EINTF_TRIGGER_FALLING, ssl_te_interrupt, 1);  
    //mt_eint_unmask(CUST_TE_TOUCH_PANEL_NUM);

    te_checktime_init(ftdev);
    te_timer_start(SPD2010_CHECK_TE_TIMER, ftdev);
    ssl_dbg_msg("te timer start");
#endif   

    sema_init(&ftdev->raw_data_lock, 1);
    err = misc_register(&touch_misc_dev);
    if (err)
    {
        ssl_warn_msg("Fail to register touch misc device.");
        goto misc_register_failed;
    }

#ifdef SUPPORT_KEY_BUTTON
    for (i = 0; i < LPM_GESTURE_KEY_CNT; i++)
        input_set_capability(misc_dev->input_dev, EV_KEY, lpm_gesture_keys[i]);
#endif	/* SUPPORT_KEY_BUTTON */

#ifdef SUPPORT_LPM
    enable_irq_wake(misc_dev->client->irq);
    device_init_wakeup(&misc_dev->client->dev, true);
    ssl_gesture_init(misc_dev);
#ifdef SUPPORT_GESTURE_DEMO
    /* input_set_capability(input, EV_KEY, 30 ); */
    for (i = 1; i < 0x100; i++)
        input_set_capability(misc_dev->input_dev, EV_KEY, i);

#endif	/* SUPPORT_GESTURE_DEMO */
#endif	/* SUPPORT_LPM*/

    if (sysfs_create_group(&client->dev.kobj, &str_attr_group)) {
        dev_err(&client->dev, "failed to create sysfs group\n");
        err = -EAGAIN;
        goto sysfs_create_failed;
    }

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
    touchscreen_class = class_create(THIS_MODULE, "touchscreen");
    if (IS_ERR_OR_NULL(touchscreen_class)) {
        pr_err("%s: create class error!\n", __func__);
        err = -EAGAIN;
        goto class_create_failed;
    }

    err = class_create_file(touchscreen_class, &class_attr_ts_info);
    if (err < 0) {
        pr_err("%s class_create_file failed!\n", __func__);
        class_destroy(touchscreen_class);
        goto class_create_file_failed;
    }
#endif

    ftdev->work_procedure = TS_NO_WORK; 

#ifndef HOST_IF_I2C_WITHOUT_EFLASH
#ifdef FW_UPDATE_BY_HEADER_ONLY
    ssl_fw_update_by_header();
#else
    err = request_firmware_nowait(THIS_MODULE, true,
            fw_name, &ftdev->client->dev, GFP_KERNEL,
                ftdev, ssl_fw_update_controller);
    if(err)
    ssl_dbg_msg("failed to schedule firmware update\n");
    int_clear_cmd(ftdev->client); 
#endif
#endif 

    probe_done_flag = 1;
    /* IRQ and locks are set up now; see ssl_boot_work() */
    if (ftdev->boot_pending)
        schedule_delayed_work(&ftdev->boot_work, SSL_BOOT_RETRY_DELAY);
    SSL_TIME("e");
    ssl_dbg_msg("#### TOUCH DRIVER PROBE ok ####");
    return 0;

#if LINUX_VERSION_CODE < KERNEL_VERSION(4,14,0)
class_create_file_failed:
class_create_failed:
#endif
sysfs_create_failed:		
    misc_deregister(&touch_misc_dev);
misc_register_failed:
    free_irq(ftdev->irq, ftdev);
irq_request_failed:
#if ESD_TIMER_ENABLE
    if (ftdev->use_esd_tmr != 0) {
        flush_work(&ftdev->tmr_work);
        esd_timer_stop(ftdev);
        destroy_workqueue(ftdev->tmr_workqueue);
    }
#endif
#ifdef TE_TIMER_ENABLE
    flush_work(&ftdev->te_tmr_work);
    destroy_workqueue(ftdev->te_tmr_workqueue);
#endif
init_config_failed:
    flush_workqueue(ftdev->workqueue);
    destroy_workqueue(ftdev->workqueue);
    ssl_hw_deint();
create_workqueue_failed:
create_input_failed:
    kfree(ftconfig);
create_config_failed:
    kfree(ftdata);
create_data_failed:
    kfree(ftdev);
create_ssl_device_failed:
i2c_check_failed:
    misc_dev = NULL;
    return err;
}

static void ssl_remove(struct i2c_client *client)
{
    struct ssl_device *ftdev = i2c_get_clientdata(client);

    if (ftdev) {
        cancel_delayed_work_sync(&ftdev->boot_work);
        down(&ftdev->work_procedure_lock);
        ftdev->work_procedure = TS_REMOVE_WORK;

#if ESD_TIMER_ENABLE
        if (ftdev->use_esd_tmr != 0) {
            flush_work(&ftdev->tmr_work);
            ssl_set_esdtime(ftdev, 0);
            ssl_dbg_msg("set esd timer interval to 0");
            esd_timer_stop(ftdev);
            ssl_dbg_msg("esd timer stop");
            destroy_workqueue(ftdev->tmr_workqueue);
        }
#endif	/* ESD_TIMER_ENABLE */
        ssl_hw_deint();
        ssl_free_header(ftdev);
        free_irq(ftdev->irq, ftdev);
        misc_deregister(&touch_misc_dev);
        destroy_workqueue(ftdev->workqueue);
#ifdef CONFIG_HAS_EARLYSUSPEND
        unregister_early_suspend(&ftdev->es);
#endif	/* CONFIG_HAS_EARLYSUSPEND */
        kfree(ftdev->ftconfig);
        kfree(ftdev->ftdata);
        up(&ftdev->work_procedure_lock);
        kfree(ftdev);
    }

    i2c_set_clientdata(client, NULL);
    //return 0;
}

#ifdef CONFIG_PM
static int ssl_suspend(struct device *dev)
{
    struct ssl_device *ftdev = NULL;

    ftdev = misc_dev;
    if(ftdev == NULL)
    {
        ssl_warn_msg("ftdev is NULL, exit\n");
        return 0;
    }
    ssl_dbg_msg("ssl_suspend-- enterring suspend mode");

    //set_TP_LPM_tap_cnt(1);
    need_lcm_reset =0; 
#ifndef SUPPORT_LPM
    ts_disable_irq();
#endif	/* SUPPORT_LPM */
    flush_workqueue(ftdev->workqueue);
    ssl_dbg_msg("ssl_suspend-- flush work");

#if ESD_TIMER_ENABLE
    if (ftdev->use_esd_tmr) {
    ssl_set_esdtime(ftdev, 0);
    ssl_dbg_msg("set esd timer interval to 0");
        flush_work(&ftdev->tmr_work);
        esd_timer_stop(ftdev);
        ssl_dbg_msg("esd timer stop");
    }
#endif	/* ESD_TIMER_ENABLE */

#ifdef TE_TIMER_ENABLE
    te_timer_stop(ftdev);
#endif 
    ssl_report_release(ftdev);
    spd2010_set_sleepin(ftdev);

#ifdef SUPPORT_LPM
    m_power_status = LPM_SUSPEND;
#endif	/* SUPPORT_LPM */

    return 0;
}

static int ssl_resume(struct device *dev)
{
    struct ssl_device *ftdev = NULL;
#ifdef SUPPORT_LPM
    int err = 0;
ts_disable_irq();
#endif	/* SUPPORT_LPM */

    ftdev = misc_dev;
    if(ftdev == NULL)
    {
        ssl_warn_msg("ftdev is NULL, exit\n");
        return 0;
    }

    ssl_warn_msg(">>>> %s ssl resume start!!!", __func__);

    spd2010_set_sleepout(ftdev);
#ifdef SUPPORT_LPM
    if (m_power_status == LPM_SUSPEND_DELAY) {
        err = lpm_end_clear(ftdev);

        if (err < 0) {
            err = -EAGAIN;
            ssl_warn_msg("fail to write reset command");
        }
    }
    m_power_status = LPM_RESUME;
#endif	/* SUPPORT_LPM */

#if ESD_TIMER_ENABLE
    if (ftdev->use_esd_tmr) {
        esd_checktime_init(ftdev);
        esd_timer_start(SPD2010_CHECK_ESD_TIMER, ftdev);
        ssl_dbg_msg("esd timer start");
    }
#endif	/* ESD_TIMER_ENABLE */

#ifdef TE_TIMER_ENABLE
        te_checktime_init(ftdev);
        te_timer_start(SPD2010_CHECK_TE_TIMER, ftdev);
#endif 

    ts_enable_irq();
    ssl_dbg_msg("\n>>>> %s spd2010 resume end!!!", __func__);
    return 0;
}

int ssl_pre_on(void)
{
#ifdef SUPPORT_LPM
    ssl_warn_msg("m_power_status=0x%04x!!", m_power_status);

    if (m_power_status == LPM_SUSPEND) {
        if (lpm_end2(misc_dev) >= 0)
            m_power_status = LPM_SUSPEND_DELAY;
    }
#endif	/* SUPPORT_LPM */
    return 0;
}

static const struct dev_pm_ops ssl_dev_pm_ops = {
    .suspend = ssl_suspend,
    .resume  = ssl_resume,
};

#else
int spd2010_suspend_ex(void)
{
    return 0;
}
int spd2010_resume_ex(void)
{
    return 0;
}
#endif	/* CONFIG_PM */

#ifdef CONFIG_OF
static struct of_device_id spd2010_match_table[] = {
    { .compatible = "solomon,spd2010",},
    { },
};
#endif

static const struct i2c_device_id ssl_id[] = {{SPD2010_NAME, 0}, {} };

MODULE_DEVICE_TABLE(i2c, ssl_id);

static struct i2c_driver spd2010_driver = {
    .driver = {
        .of_match_table = spd2010_match_table,
        .owner = THIS_MODULE,
        .name = SPD2010_NAME,
#ifdef CONFIG_PM
    .pm = &ssl_dev_pm_ops,
#endif

    },

    .probe = ssl_probe,
    .remove = ssl_remove,
    .id_table = ssl_id,
};

static int ssl_touch_init(void)
{
    int err = 0;
    ssl_dbg_msg("SPD2010 touch panel driver init\n");

    err = i2c_add_driver(&spd2010_driver);
    if (err) {
        ssl_err_msg("add SPD2010 i2c driver failed");
    }
    return err;
}

static void __exit ssl_touch_exit(void)
{
    ssl_dbg_msg("SPD2010 touch panel driver exit\n");
    i2c_del_driver(&spd2010_driver);
}

module_init(ssl_touch_init);
module_exit(ssl_touch_exit);

MODULE_AUTHOR("Solomon Systech (ShenZhen) Limited");
MODULE_DESCRIPTION("ssd2010 Touchscreen Driver "DRIVER_VRESION);
MODULE_LICENSE("GPL V2");


#include <stdint.h>
#include "icm20948_regs.h"
#include "icm20948.h"
#include "hal.h"

/* PRIVATE */
static void icm20948_write_reg(icm20948_t *icm20948, uint8_t reg,  uint8_t *data, uint16_t len){
    icm20948->spi_cs_set(0);
    icm20948->spi_transmit(&reg, 1);
    icm20948->spi_transmit(data, len);
    icm20948->spi_cs_set(1);
}

static void icm20948_read_reg(icm20948_t *icm20948, uint8_t reg, uint8_t *data, uint16_t len){
    icm20948->spi_cs_set(0);
    uint8_t addr_read = reg | (0x01 << 7);
    icm20948->spi_transmit(&addr_read, 1);
    icm20948->spi_receive(data, len);
    icm20948->spi_cs_set(1);
}
/* PUBLIC */

uint32_t icm20948_register(icm20948_t *icm20948, void *spi_cs_set, void *spi_transmit, void *spi_receive){
    if(!spi_transmit ||!spi_receive || !spi_cs_set) return 1;
    icm20948->spi_transmit = spi_transmit;
    icm20948->spi_receive = spi_receive;
    icm20948->spi_cs_set = spi_cs_set;
    return 0;
}

void icm20948_write_bank0(icm20948_t *icm20948, icm2094_bank0_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK0){
        uint8_t data = ICM20948_BANK0;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK0;
    }
    icm20948_write_reg(icm20948, reg, data, len);
}

void icm20948_read_bank0(icm20948_t *icm20948, icm2094_bank0_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK0){
        uint8_t data = ICM20948_BANK0;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK0;
    }
    icm20948_read_reg(icm20948, reg, data, len);
}

void icm20948_write_bank1(icm20948_t *icm20948, icm2094_bank1_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK1){
        uint8_t data = ICM20948_BANK1;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK1;
    }
    icm20948_write_reg(icm20948, reg, data, len);
}

void icm20948_read_bank1(icm20948_t *icm20948, icm2094_bank1_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK1){
        uint8_t data = ICM20948_BANK1;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK1;
    }
    icm20948_read_reg(icm20948, reg, data, len);
}

void icm20948_write_bank2(icm20948_t *icm20948, icm2094_bank2_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK2){
        uint8_t data = ICM20948_BANK2;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK2;
    }
    icm20948_write_reg(icm20948, reg, data, len);
}

void icm20948_read_bank2(icm20948_t *icm20948, icm2094_bank2_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK2){
        uint8_t data = ICM20948_BANK2;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK2;
    }
    icm20948_read_reg(icm20948, reg, data, len);
}

void icm20948_write_bank3(icm20948_t *icm20948, icm2094_bank3_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK3){
        uint8_t data = ICM20948_BANK3;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK3;
    }
    icm20948_write_reg(icm20948, reg, data, len);
}

void icm20948_read_bank3(icm20948_t *icm20948, icm2094_bank3_reg_t reg, uint8_t *data, uint16_t len){
    if(icm20948->cur_bank != ICM20948_BANK3){
        uint8_t data = ICM20948_BANK3;
        icm20948_write_reg(icm20948, ICM20948_REG_REG_BANK_SEL, &data, 1);
        icm20948->cur_bank = ICM20948_BANK3;
    }
    icm20948_read_reg(icm20948, reg, data, len);
}

void icm20948_init(icm20948_t *icm20948){
    // a typical time of 11ms and a max of 100ms must be waited from imu power on
    // it is assumed that this condition is met

    //immediately set I2C_IF_DIS to 1 to out icm in spi mode only
    //enable i2c master for accessing magnetometer
    uint8_t ctrl_data = ICM20948_FLD_I2C_IF_DIS | ICM20948_FLD_I2C_MST_EN;
    icm20948_write_bank0(icm20948, ICM20948_REG_USER_CTRL, &ctrl_data, 1);

}




// set I2C_IF_DIS immediately

//spi writes, first bit is r/w then 7 bit address followed by 8 bits of data


//Delay time in μs = (DELAY_TIMEH * 256 + DELAY_TIMEL) * 0.9645
//X_acceleration = ACCEL_XOUT/Accel_Sensitivity
//Y_acceleration = ACCEL_YOUT/Accel_Sensitivity
//Z_acceleration = ACCEL_ZOUT/Accel_Sensitivity
//X_angular_rate = GYRO_XOUT/Gyro_Sensitivity
//Y_angular_rate = GYRO_YOUT/Gyro_Sensitivity
//Z_angular_rate = GYRO_ZOUT/Gyro_Sensitivity
//TEMP_degC = ((TEMP_OUT – RoomTemp_Offset)/Temp_Sensitivity) + 21degC

//ODR is computed as follows: 1.125 kHz/(1+ACCEL_SMPLRT_DIV[11:0])

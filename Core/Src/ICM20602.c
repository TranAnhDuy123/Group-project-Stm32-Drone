/**

 * ICM20602.c
 * @author ChrisP @ M-HIVE

 * This library source code has been created for STM32F4. Only supports SPI.
 *
 * Development environment specifics:
 * STM32CubeIDE 1.0.0
 * STM32CubeF4 FW V1.24.1
 * STM32F4 LL Driver(SPI) and HAL Driver(RCC for HAL_Delay() function)
 *
 * Created by ChrisP(Wonyeob Park) @ M-HIVE Embedded Academy, July, 2019
 * Rev. 1.0
 *
 * https://github.com/ChrisWonyeobPark/
*/

/**
 * @brief ICM20602 structure definition.
 */

#include "ICM20602.h"
 
// Use the CubeMX-generated I2C1 handle.
extern I2C_HandleTypeDef hi2c1;

Struct_ICM20602 ICM20602;
int32_t gyro_x_offset = 0, gyro_y_offset = 0, gyro_z_offset = 0; // To remove offset
int32_t accel_x_offset = 0, accel_y_offset = 0, accel_z_offset = 0;

static void ICM20602_GPIO_IntInit(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	__HAL_RCC_GPIOC_CLK_ENABLE();

	GPIO_InitStruct.Pin = ICM20602_INT_PIN;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(ICM20602_INT_PORT, &GPIO_InitStruct);
}

static HAL_StatusTypeDef ICM20602_I2C_Read(uint8_t reg_addr, uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Read(&hi2c1, ICM20602_I2C_ADDR_8BIT, reg_addr, I2C_MEMADD_SIZE_8BIT, data, len, 100);
}

static HAL_StatusTypeDef ICM20602_I2C_Write(uint8_t reg_addr, const uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Write(&hi2c1, ICM20602_I2C_ADDR_8BIT, reg_addr, I2C_MEMADD_SIZE_8BIT, (uint8_t*)data, len, 100);
}

uint8_t ICM20602_Readbyte(uint8_t reg_addr)
{
	uint8_t val = 0;
	(void)ICM20602_I2C_Read(reg_addr, &val, 1);
	return val;
}

void ICM20602_Readbytes(unsigned char reg_addr, unsigned char len, unsigned char* data)
{
	// If the I2C read fails, don't leave stale 0xFF data in the caller buffer.
	if (ICM20602_I2C_Read((uint8_t)reg_addr, data, (uint16_t)len) != HAL_OK) {
		memset(data, 0, len);
	}
}

void ICM20602_Writebyte(uint8_t reg_addr, uint8_t val)
{
	(void)ICM20602_I2C_Write(reg_addr, &val, 1);
}

void ICM20602_Writebytes(unsigned char reg_addr, unsigned char len, unsigned char* data)
{
	(void)ICM20602_I2C_Write((uint8_t)reg_addr, data, (uint16_t)len);
}

void ICM20602_Calibration(void)
{
	int32_t ag[6] = {0,0,0,0,0,0}; // acc x,y,z, gyro x,y,z
	short accel[3], gyro[3];
	int samples = 1000;

	printf("Calibrating IMU... Keep Stationary for 2s...\n");
	// Reset offsets to 0 before calibrating
	gyro_x_offset = gyro_y_offset = gyro_z_offset = 0;
	accel_x_offset = accel_y_offset = accel_z_offset = 0;
	
	HAL_Delay(500);

	for(int i=0; i<samples; i++)
	{
		ICM20602_Get6AxisRawData(accel, gyro); // returns raw because offsets are 0
		
		ag[0] += accel[0];
		ag[1] += accel[1];
		ag[2] += accel[2];
		
		ag[3] += gyro[0];
		ag[4] += gyro[1];
		ag[5] += gyro[2];

		HAL_Delay(2);
	}

	accel_x_offset = ag[0] / samples;
	accel_y_offset = ag[1] / samples;
	// 16g scale -> 2048 LSB/g. 
	// If mounted UPSIDE DOWN, Z should measure -1g (-2048 LSB) when flat.
	// So offset = Measured - Expected = Measured - (-2048) = Measured + 2048.
	accel_z_offset = (ag[2] / samples) + 2048;

	gyro_x_offset = ag[3] / samples;
	gyro_y_offset = ag[4] / samples;
	gyro_z_offset = ag[5] / samples;

	printf("IMU Calibrated.\n");
	printf("Acc Offsets: %ld %ld %ld\n", accel_x_offset, accel_y_offset, accel_z_offset);
	printf("Gyro Offsets: %ld %ld %ld\n", gyro_x_offset, gyro_y_offset, gyro_z_offset);
}

int ICM20602_Initialization(void)
{

	uint8_t who_am_i = 0;
	int16_t accel_raw_data[3] = {0};  // To remove offset
	int16_t gyro_raw_data[3] = {0};   // To remove offset
	
	#if ICM20602_USE_INT
	ICM20602_GPIO_IntInit();
	#endif
	
	printf("Checking ICM20602...");
	
	// check WHO_AM_I (0x75)
	who_am_i = ICM20602_Readbyte(WHO_AM_I); 

	// who am i = 0x12
	if(who_am_i == 0x12)
	{
		printf("\nICM20602 who_am_i = 0x%02x...OK\n\n", who_am_i);
	}
	// recheck
	else if(who_am_i != 0x12)
	{
		who_am_i = ICM20602_Readbyte(WHO_AM_I); // check again WHO_AM_I (0x75)

		if (who_am_i != 0x12){
			printf( "ICM20602 Not OK: 0x%02x Should be 0x%02x\n", who_am_i, 0x12);
			return 1; //ERROR
		}
	}
	
	// Reset ICM20602
	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x80); //Reset ICM20602
	HAL_Delay(50);

	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x01); // Enable Temperature sensor(bit4-0), Use PLL(bit2:0-01)
									// 온도센서 끄면 자이로 값 이상하게 출력됨
	HAL_Delay(50);

	// PWR_MGMT_2 0x6C
	// NOTE: For roll/pitch from accel + gyro plotting, accelerometer must be enabled.
	ICM20602_Writebyte(PWR_MGMT_2, 0x00); // Enable Acc(bit5:3-000), Enable Gyro(bit2:0-000)
	HAL_Delay(50);
	
	// set sample rate to 1000Hz and apply a software filter
	ICM20602_Writebyte(SMPLRT_DIV, 0x00);
	HAL_Delay(50);
	
	// Gyro DLPF Config
	//ICM20602_Writebyte(CONFIG, 0x00); // Gyro LPF fc 250Hz(bit2:0-000)
	ICM20602_Writebyte(CONFIG, 0x03); // Gyro LPF fc 41Hz(bit2:0-010) at 1kHz sample rate
	HAL_Delay(50);

	// GYRO_CONFIG 0x1B
	ICM20602_Writebyte(GYRO_CONFIG, 0x18); // Gyro sensitivity 2000 dps(bit4:3-11), FCHOICE (bit1:0-00)
	HAL_Delay(50);

	// ACCEL_CONFIG 0x1C
	ICM20602_Writebyte(ACCEL_CONFIG, 0x18); // Acc sensitivity 16g
	HAL_Delay(50);
	
	// ACCEL_CONFIG2 0x1D
	ICM20602_Writebyte(ACCEL_CONFIG2, 0x03); // Acc FCHOICE 1kHz(bit3-0), DLPF fc 20Hz(bit2:0-011) which means that the bandwidth is 20Hz and delay is 8.5ms
	HAL_Delay(50);
	
	// Enable Interrupts when data is ready
	ICM20602_Writebyte(INT_ENABLE, 0x01); // Enable DRDY Interrupt
	HAL_Delay(50);
	
	// Perform Calibration
	ICM20602_Calibration();

	return 0; //OK
}

void ICM20602_Get6AxisRawData(short* accel, short* gyro)
{
	unsigned char data[14];
	ICM20602_Readbytes(ACCEL_XOUT_H, 14, data);
	
	int16_t rax = (data[0] << 8) | data[1];
	int16_t ray = (data[2] << 8) | data[3];
	int16_t raz = (data[4] << 8) | data[5];

	int16_t rgx = (data[8] << 8) | data[9];
	int16_t rgy = (data[10] << 8) | data[11];
	int16_t rgz = (data[12] << 8) | data[13];

	accel[0] = rax - (int16_t)accel_x_offset;
	accel[1] = ray - (int16_t)accel_y_offset;
	accel[2] = raz - (int16_t)accel_z_offset;

	gyro[0] = rgx - (int16_t)gyro_x_offset;
	gyro[1] = rgy - (int16_t)gyro_y_offset;
	gyro[2] = rgz - (int16_t)gyro_z_offset;
}

void ICM20602_Get3AxisGyroRawData(short* gyro)
{
	unsigned char data[6];
	ICM20602_Readbytes(GYRO_XOUT_H, 6, data);
	
	gyro[0] = ((data[0] << 8) | data[1]);
	gyro[1] = ((data[2] << 8) | data[3]);
	gyro[2] = ((data[4] << 8) | data[5]);
}

void ICM20602_Get3AxisAccRawData(short* accel)
{
	unsigned char data[6];
	ICM20602_Readbytes(ACCEL_XOUT_H, 6, data);
	
	accel[0] = ((data[0] << 8) | data[1]);
	accel[1] = ((data[2] << 8) | data[3]);
	accel[2] = ((data[4] << 8) | data[5]);
}

int ICM20602_DataReady(void)
{
	#if ICM20602_USE_INT
	return (HAL_GPIO_ReadPin(ICM20602_INT_PORT, ICM20602_INT_PIN) == GPIO_PIN_SET) ? 1 : 0;
	#else
	return 1;
	#endif
}

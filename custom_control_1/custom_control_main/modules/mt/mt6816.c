#include "mt6816.h"
SPIInstance *mt6816_ins;
static Mt6816_s mt6816;

static SPI_Init_Config_s config = {
	.spi_handle = &hspi1,
    .GPIOx = GPIOA,
    .cs_pin = GPIO_PIN_4,
    .spi_work_mode = SPI_BLOCK_MODE,
};

static void Mt6816_SPI_Init(SPI_Init_Config_s *conf)
{
    mt6816_ins->GPIOx=conf->GPIOx;
    mt6816_ins->cs_pin=conf->cs_pin;
    mt6816_ins = SPIRegister(conf);
}
void Mt6816Init()
{
	Mt6816_SPI_Init(&config);
	mt6816.Spi_TxData[0]        =0x83;
	mt6816.Spi_TxData[1]        =0xff;
	mt6816.Spi_TxData[2]        =0xff;
	mt6816.Spi_TxData[3]        =0xff;
}
unsigned int ReadMt6816Angle()
{
	SPITransRecv(mt6816_ins, &mt6816.Spi_TxData[0], &mt6816.Spi_pRxData[0],0x03);
	uint8_t	status = mt6816.Spi_pRxData[2]&0x02; 
	if(status==0)
	mt6816.Angle =(((mt6816.Spi_pRxData[1]&0x00ff)<<8)|(mt6816.Spi_pRxData[2]&0x00fc))>>2;;////14bits 
	return mt6816.Angle;
}
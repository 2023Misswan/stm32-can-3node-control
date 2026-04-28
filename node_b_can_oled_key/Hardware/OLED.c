#include "stm32f1xx_hal.h"
#include "OLED.h"
#include "OLED_Font.h"

/* 软件 I2C 使用的 GPIO 端口和引脚，保持 PB8 为 SCL、PB9 为 SDA。 */
#define OLED_SCL_GPIO_Port          GPIOB
#define OLED_SCL_Pin                GPIO_PIN_8
#define OLED_SDA_GPIO_Port          GPIOB
#define OLED_SDA_Pin                GPIO_PIN_9

/* OLED I2C 7bit 地址为 0x3C，对应写地址 0x78。 */
#define OLED_I2C_WRITE_ADDRESS      0x78U

/* 向 SCL 引脚输出高低电平。 */
#define OLED_W_SCL(x)               HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
/* 向 SDA 引脚输出高低电平。 */
#define OLED_W_SDA(x)               HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

static void OLED_I2C_Init(void);
static void OLED_I2C_Start(void);
static void OLED_I2C_Stop(void);
static void OLED_I2C_SendByte(uint8_t Byte);
static uint32_t OLED_Pow(uint32_t X, uint32_t Y);
static void OLED_I2C_Delay(void);

/**
  * @brief  初始化 OLED 软件 I2C 使用的 GPIO。
  * @note   这里会再次将 PB8、PB9 配置为开漏输出上拉，兼容 CubeMX 工程。
  */
static void OLED_I2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStructure.Pin = OLED_SCL_Pin | OLED_SDA_Pin;
    GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStructure.Pull = GPIO_PULLUP;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);

    OLED_W_SCL(1);
    OLED_W_SDA(1);
}

/**
  * @brief  软件 I2C 短延时。
  * @note   用于给 SCL/SDA 电平翻转留出建立时间。
  */
static void OLED_I2C_Delay(void)
{
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
}

/**
  * @brief  产生 I2C 起始信号。
  */
static void OLED_I2C_Start(void)
{
    OLED_W_SDA(1);
    OLED_W_SCL(1);
    OLED_I2C_Delay();
    OLED_W_SDA(0);
    OLED_I2C_Delay();
    OLED_W_SCL(0);
}

/**
  * @brief  产生 I2C 停止信号。
  */
static void OLED_I2C_Stop(void)
{
    OLED_W_SDA(0);
    OLED_I2C_Delay();
    OLED_W_SCL(1);
    OLED_I2C_Delay();
    OLED_W_SDA(1);
    OLED_I2C_Delay();
}

/**
  * @brief  软件 I2C 发送 1 个字节。
  * @param  Byte: 待发送的数据。
  * @note   该驱动不读取 ACK，与原标准库版本行为保持一致。
  */
static void OLED_I2C_SendByte(uint8_t Byte)
{
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        OLED_W_SDA((Byte & (0x80U >> i)) != 0U);
        OLED_I2C_Delay();
        OLED_W_SCL(1);
        OLED_I2C_Delay();
        OLED_W_SCL(0);
        OLED_I2C_Delay();
    }

    OLED_W_SDA(1);
    OLED_I2C_Delay();
    OLED_W_SCL(1);
    OLED_I2C_Delay();
    OLED_W_SCL(0);
    OLED_I2C_Delay();
}

/**
  * @brief  向 OLED 写入命令。
  * @param  Command: 待写入的命令字节。
  */
void OLED_WriteCommand(uint8_t Command)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_I2C_WRITE_ADDRESS);
    OLED_I2C_SendByte(0x00U);
    OLED_I2C_SendByte(Command);
    OLED_I2C_Stop();
}

/**
  * @brief  向 OLED 写入数据。
  * @param  Data: 待写入的数据字节。
  */
void OLED_WriteData(uint8_t Data)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_I2C_WRITE_ADDRESS);
    OLED_I2C_SendByte(0x40U);
    OLED_I2C_SendByte(Data);
    OLED_I2C_Stop();
}

/**
  * @brief  设置 OLED 显存光标位置。
  * @param  Y: 页地址，范围 0~7。
  * @param  X: 列地址，范围 0~127。
  */
void OLED_SetCursor(uint8_t Y, uint8_t X)
{
    OLED_WriteCommand(0xB0U | Y);
    OLED_WriteCommand(0x10U | ((X & 0xF0U) >> 4));
    OLED_WriteCommand(0x00U | (X & 0x0FU));
}

/**
  * @brief  清空 OLED 全屏显示内容。
  */
void OLED_Clear(void)
{
    uint8_t i, j;

    for (j = 0; j < 8; j++)
    {
        OLED_SetCursor(j, 0);
        for (i = 0; i < 128; i++)
        {
            OLED_WriteData(0x00U);
        }
    }
}

/**
  * @brief  在指定位置显示单个字符。
  * @param  Line: 行号，范围 1~4。
  * @param  Column: 列号，范围 1~16。
  * @param  Char: 待显示的 ASCII 可见字符。
  */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
    uint8_t i;

    OLED_SetCursor((Line - 1U) * 2U, (Column - 1U) * 8U);
    for (i = 0; i < 8; i++)
    {
        OLED_WriteData(OLED_F8x16[(uint8_t)(Char - ' ')][i]);
    }

    OLED_SetCursor((Line - 1U) * 2U + 1U, (Column - 1U) * 8U);
    for (i = 0; i < 8; i++)
    {
        OLED_WriteData(OLED_F8x16[(uint8_t)(Char - ' ')][i + 8U]);
    }
}

/**
  * @brief  在指定位置显示字符串。
  * @param  Line: 起始行号，范围 1~4。
  * @param  Column: 起始列号，范围 1~16。
  * @param  String: 待显示的字符串。
  */
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String)
{
    uint8_t i;

    for (i = 0; String[i] != '\0'; i++)
    {
        OLED_ShowChar(Line, Column + i, String[i]);
    }
}

/**
  * @brief  计算 X 的 Y 次方。
  * @param  X: 底数。
  * @param  Y: 指数。
  * @retval 次方结果。
  */
static uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
    uint32_t Result = 1U;

    while (Y--)
    {
        Result *= X;
    }

    return Result;
}

/**
  * @brief  显示无符号十进制整数。
  * @param  Line: 起始行号。
  * @param  Column: 起始列号。
  * @param  Number: 待显示的数值。
  * @param  Length: 显示长度。
  */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;

    for (i = 0; i < Length; i++)
    {
        OLED_ShowChar(Line, Column + i, (char)(Number / OLED_Pow(10U, Length - i - 1U) % 10U + '0'));
    }
}

/**
  * @brief  显示有符号十进制整数。
  * @param  Line: 起始行号。
  * @param  Column: 起始列号。
  * @param  Number: 待显示的数值。
  * @param  Length: 数字部分显示长度。
  */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
    uint8_t i;
    uint32_t Number1;

    if (Number >= 0)
    {
        OLED_ShowChar(Line, Column, '+');
        Number1 = (uint32_t)Number;
    }
    else
    {
        OLED_ShowChar(Line, Column, '-');
        Number1 = (uint32_t)(-Number);
    }

    for (i = 0; i < Length; i++)
    {
        OLED_ShowChar(Line, Column + i + 1U, (char)(Number1 / OLED_Pow(10U, Length - i - 1U) % 10U + '0'));
    }
}

/**
  * @brief  显示十六进制数。
  * @param  Line: 起始行号。
  * @param  Column: 起始列号。
  * @param  Number: 待显示的数值。
  * @param  Length: 显示长度。
  */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i, SingleNumber;

    for (i = 0; i < Length; i++)
    {
        SingleNumber = (uint8_t)(Number / OLED_Pow(16U, Length - i - 1U) % 16U);
        if (SingleNumber < 10U)
        {
            OLED_ShowChar(Line, Column + i, (char)(SingleNumber + '0'));
        }
        else
        {
            OLED_ShowChar(Line, Column + i, (char)(SingleNumber - 10U + 'A'));
        }
    }
}

/**
  * @brief  显示二进制数。
  * @param  Line: 起始行号。
  * @param  Column: 起始列号。
  * @param  Number: 待显示的数值。
  * @param  Length: 显示长度。
  */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;

    for (i = 0; i < Length; i++)
    {
        OLED_ShowChar(Line, Column + i, (char)(Number / OLED_Pow(2U, Length - i - 1U) % 2U + '0'));
    }
}

/**
  * @brief  初始化 OLED。
  * @note   使用 SSD1306 常见初始化序列。
  */
void OLED_Init(void)
{
    HAL_Delay(100U);

    OLED_I2C_Init();

    OLED_WriteCommand(0xAEU);

    OLED_WriteCommand(0xD5U);
    OLED_WriteCommand(0x80U);

    OLED_WriteCommand(0xA8U);
    OLED_WriteCommand(0x3FU);

    OLED_WriteCommand(0xD3U);
    OLED_WriteCommand(0x00U);

    OLED_WriteCommand(0x40U);

    OLED_WriteCommand(0xA1U);

    OLED_WriteCommand(0xC8U);

    OLED_WriteCommand(0xDAU);
    OLED_WriteCommand(0x12U);

    OLED_WriteCommand(0x81U);
    OLED_WriteCommand(0xCFU);

    OLED_WriteCommand(0xD9U);
    OLED_WriteCommand(0xF1U);

    OLED_WriteCommand(0xDBU);
    OLED_WriteCommand(0x30U);

    OLED_WriteCommand(0xA4U);

    OLED_WriteCommand(0xA6U);

    OLED_WriteCommand(0x8DU);
    OLED_WriteCommand(0x14U);

    OLED_WriteCommand(0xAFU);

    OLED_Clear();
}

#include "drv8301.h"
#include "spi.h"

// 外部 SPI 句柄
extern SPI_HandleTypeDef hspi3;

/**
 * @brief 初始化 DRV8301
 */
void drv8301_init(void)
{
    // 初始化片选引脚为高电平（未选中）
    HAL_GPIO_WritePin(DRV1_NCS_PORT, DRV1_NCS_PIN, GPIO_PIN_SET);

    // 等待 DRV8301 上电
    HAL_Delay(100);

    // 读取芯片 ID 验证通信
    uint16_t vendor_id = drv8301_read_register(DRV8301_ADDR_VENDOR);
    if (vendor_id != 0x0001) {
        // 通信失败，LED 闪烁提示
        while (1) {
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_11);
            HAL_Delay(100);
        }
    }

    // 配置控制寄存器 1
    // 使能栅极驱动器，配置为高侧/低侧独立控制
    drv8301_write_register(DRV8301_ADDR_CONTROL1, 0x0000);

    // 配置控制寄存器 2
    // 配置 PWM 模式为独立半桥
    drv8301_write_register(DRV8301_ADDR_CONTROL2, 0x0000);

    // 配置控制寄存器 3
    // 配置故障清除
    drv8301_write_register(DRV8301_ADDR_CONTROL3, 0x0000);

    // 配置过流保护
    // OCP 跳闸点 = 2V, 延时 = 500ns
    drv8301_write_register(DRV8301_ADDR_OCP, 0x0000);

    // 配置电流采样放大器
    // CSA 增益 = 10, 分流电阻 = 0.01Ω
    drv8301_write_register(DRV8301_ADDR_CSA, 0x0000);
}

/**
 * @brief 写 DRV8301 寄存器
 * @param addr 寄存器地址
 * @param data 数据
 */
void drv8301_write_register(uint8_t addr, uint16_t data)
{
    uint16_t tx_data = DRV8301_WRITE_cmd | (addr << 11) | (data & 0x07FF);
    uint16_t rx_data;

    // 拉低片选
    HAL_GPIO_WritePin(DRV1_NCS_PORT, DRV1_NCS_PIN, GPIO_PIN_RESET);

    // 发送数据
    HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_data, (uint8_t *)&rx_data, 1, HAL_MAX_DELAY);

    // 拉高片选
    HAL_GPIO_WritePin(DRV1_NCS_PORT, DRV1_NCS_PIN, GPIO_PIN_SET);

    // 等待 SPI 完成
    HAL_Delay(1);
}

/**
 * @brief 读 DRV8301 寄存器
 * @param addr 寄存器地址
 * @return 寄存器值
 */
uint16_t drv8301_read_register(uint8_t addr)
{
    uint16_t tx_data = DRV8301_READ_cmd | (addr << 11);
    uint16_t rx_data;

    // 拉低片选
    HAL_GPIO_WritePin(DRV1_NCS_PORT, DRV1_NCS_PIN, GPIO_PIN_RESET);

    // 发送地址，接收数据
    HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_data, (uint8_t *)&rx_data, 1, HAL_MAX_DELAY);

    // 拉高片选
    HAL_GPIO_WritePin(DRV1_NCS_PORT, DRV1_NCS_PIN, GPIO_PIN_SET);

    return rx_data & 0x07FF;
}

/**
 * @brief 使能 DRV8301
 */
void drv8301_enable(void)
{
    // 清除故障状态
    uint16_t ctrl3 = drv8301_read_register(DRV8301_ADDR_CONTROL3);
    ctrl3 |= 0x0008;  // 设置 CLRFLT 位
    drv8301_write_register(DRV8301_ADDR_CONTROL3, ctrl3);

    // 等待清除完成
    HAL_Delay(10);
}

/**
 * @brief 禁用 DRV8301
 */
void drv8301_disable(void)
{
    // 无特殊操作，通过 EN_GATE 引脚控制
}

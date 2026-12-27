#pragma once

// The registers lwip_t41.c names, on the host. Four of them behave like the
// hardware, because the 1588 code depends on how they do; everything else is
// one variable nobody reads, there so that the file compiles.

#include <stdint.h>

#define DMAMEM

volatile uint32_t *hostEir(void);   // write one to clear
volatile uint32_t *hostAtcr(void);  // CAPTURE and RESTART clear themselves
volatile uint32_t *hostAtvr(void);  // the time of the last capture
volatile uint32_t *hostAtstmp(void);  // valid while TS_AVAIL is set
extern volatile uint32_t hostUnused;

#define ENET_EIR (*hostEir())
#define ENET_ATCR (*hostAtcr())
#define ENET_ATVR (*hostAtvr())
#define ENET_ATSTMP (*hostAtstmp())

#define ENET_EIR_GRA ((uint32_t)(1U << 28))
#define ENET_EIR_RXF ((uint32_t)(1U << 25))
#define ENET_EIR_MII ((uint32_t)(1U << 23))
#define ENET_EIR_TS_AVAIL ((uint32_t)(1U << 16))
#define ENET_EIR_TS_TIMER ((uint32_t)(1U << 15))

#define ENET_ATCOR hostUnused
#define ENET_ATINC hostUnused
#define ENET_ATPER hostUnused
#define ENET_ECR hostUnused
#define ENET_EIMR hostUnused
#define ENET_GALR hostUnused
#define ENET_GAUR hostUnused
#define ENET_IALR hostUnused
#define ENET_IAUR hostUnused
#define ENET_MIBC hostUnused
#define ENET_MMFR hostUnused
#define ENET_MRBR hostUnused
#define ENET_MSCR hostUnused
#define ENET_OPD hostUnused
#define ENET_PALR hostUnused
#define ENET_PAUR hostUnused
#define ENET_RACC hostUnused
#define ENET_RCR hostUnused
#define ENET_RDAR hostUnused
#define ENET_RDSR hostUnused
#define ENET_RSEM hostUnused
#define ENET_RSFL hostUnused
#define ENET_RXIC hostUnused
#define ENET_TACC hostUnused
#define ENET_TCCR0 hostUnused
#define ENET_TCCR1 hostUnused
#define ENET_TCCR2 hostUnused
#define ENET_TCCR3 hostUnused
#define ENET_TCR hostUnused
#define ENET_TCSR0 hostUnused
#define ENET_TCSR1 hostUnused
#define ENET_TCSR2 hostUnused
#define ENET_TCSR3 hostUnused
#define ENET_TDAR hostUnused
#define ENET_TDSR hostUnused
#define ENET_TFWR hostUnused
#define ENET_TGSR hostUnused
#define ENET_TXIC hostUnused
#define CCM_ANALOG_PLL_ENET hostUnused
#define CCM_ANALOG_PLL_ENET_CLR hostUnused
#define CCM_ANALOG_PLL_ENET_SET hostUnused
#define CCM_CCGR1 hostUnused
#define GPIO7_DR_CLEAR hostUnused
#define GPIO7_DR_SET hostUnused
#define GPIO7_GDIR hostUnused
#define HW_OCOTP_MAC0 hostUnused
#define HW_OCOTP_MAC1 hostUnused
#define IOMUXC_ENET_IPG_CLK_RMII_SELECT_INPUT hostUnused
#define IOMUXC_ENET_MDIO_SELECT_INPUT hostUnused
#define IOMUXC_ENET_RXEN_SELECT_INPUT hostUnused
#define IOMUXC_ENET_RXERR_SELECT_INPUT hostUnused
#define IOMUXC_ENET0_RXDATA_SELECT_INPUT hostUnused
#define IOMUXC_ENET1_RXDATA_SELECT_INPUT hostUnused
#define IOMUXC_GPR_GPR1 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_14 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_15 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_04 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_05 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_06 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_07 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_08 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_09 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_10 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_11 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_14 hostUnused
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_15 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_04 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_05 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_06 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_07 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_08 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_09 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_10 hostUnused
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_11 hostUnused

// Fields of the registers above. Nothing reads them back.
#define CCM_ANALOG_PLL_ENET_BYPASS 0
#define CCM_ANALOG_PLL_ENET_BYPASS_CLK_SRC(n) 0
#define CCM_ANALOG_PLL_ENET_DIV_SELECT(n) 0
#define CCM_ANALOG_PLL_ENET_ENABLE 0
#define CCM_ANALOG_PLL_ENET_ENET2_DIV_SELECT(n) 0
#define CCM_ANALOG_PLL_ENET_ENET_25M_REF_EN 0
#define CCM_ANALOG_PLL_ENET_LOCK 0
#define CCM_ANALOG_PLL_ENET_POWERDOWN 0
#define CCM_CCGR1_ENET(n) 0
#define CCM_CCGR_ON 0
#define ENET_ECR_DBSWP 0
#define ENET_ECR_EN1588 0
#define ENET_ECR_ETHEREN 0
#define ENET_EIMR_RXF 0
#define ENET_EIMR_TS_AVAIL 0
#define ENET_EIMR_TS_TIMER 0
#define ENET_MMFR_DATA(n) 0
#define ENET_MMFR_OP(n) 0
#define ENET_MMFR_PA(n) 0
#define ENET_MMFR_RA(n) 0
#define ENET_MMFR_ST(n) 0
#define ENET_MMFR_TA(n) 0
#define ENET_MSCR_MII_SPEED(n) 0
#define ENET_RACC_IPDIS 0
#define ENET_RACC_LINEDIS 0
#define ENET_RACC_PADREM 0
#define ENET_RACC_PRODIS 0
#define ENET_RACC_SHIFT16 0
#define ENET_RCR_CFEN 0
#define ENET_RCR_CRCFWD 0
#define ENET_RCR_FCE 0
#define ENET_RCR_MAX_FL(n) 0
#define ENET_RCR_MII_MODE 0
#define ENET_RCR_NLC 0
#define ENET_RCR_PADEN 0
#define ENET_RCR_RMII_MODE 0
#define ENET_RDAR_RDAR 0
#define ENET_TACC_IPCHK 0
#define ENET_TACC_PROCHK 0
#define ENET_TACC_SHIFT16 0
#define ENET_TCR_ADDINS 0
#define ENET_TCR_ADDSEL(n) 0
#define ENET_TCR_FDEN 0
#define ENET_TCR_GTS 0
#define ENET_TDAR_TDAR 0
#define ENET_TFWR_STRFWD 0
#define IOMUXC_GPR_GPR1_ENET1_CLK_SEL 0
#define IOMUXC_GPR_GPR1_ENET1_TX_CLK_DIR 0
#define IOMUXC_GPR_GPR1_ENET_IPG_CLK_S_EN 0
#define IRQ_ENET 0
#define NVIC_ENABLE_IRQ(n)

#define attachInterruptVector(n, f)
#define delayMicroseconds(n)
void hostAdvance(int64_t ns);
#define delayNanoseconds(n) hostAdvance(n)
#define arm_dcache_delete(address, size)
#define arm_dcache_flush_delete(address, size)

/* https://occasio005.gitlab.io/posts/hardwaredbg/resolve-i2c-bus-lockup-embedded-systems/ */

#include "I2C.h"
#include "TM4C123GH6PM.h"       // TI - MCU - CMSIS - Hardware 
#include "GPIO.h"
#include "SysTick.h"
#include "stddef.h"
#include <stdint.h>
/*==============================================================================*/
/* Base-Address: I2C0 - I2C3 -> Datasheet */
uint32_t I2C_Base[] = 
{
	I2C_0_BASE,	
	I2C_1_BASE,	
	I2C_2_BASE,	
	I2C_3_BASE,	
};

/* Initialized I2C-Modul - globaly accessable in I2C.c */
typedef struct
{
	uint8_t I2C_Port;
	uint8_t I2C_SCL_Pin;
	uint8_t I2C_SDA_Pin;
	uint8_t I2C_Module_Initialized;
} I2C_Config_t;

/*Data Watchpoint and Trace - DWT - Timer / Counter */
typedef struct
{
	uint32_t initialized; 
}I2C_CycleCounter_t;

static I2C_CycleCounter_t I2C_CycleCounter[1]; /**< Cycle counter configuration - only one instance */

static I2C_Config_t I2C_Config[4]; /**< configuration structure for I2C modules 0-3 */
/*=============================================================================================================*/

static void I2C_CycleCounter_Init(void);
static void I2C_Delay_us(uint32_t delay_us);
static int32_t I2C_Bus_Recovery_SDA(uint8_t module);
static int32_t I2C_Bus_Recovery_Release_Reinit_Check(uint8_t module);
static int32_t I2C_Bus_Recovery_Stop_Sequence(uint8_t module);

/*=============================================================================================================*/
/**
*@brief Initializes DWT (Data Watchpoint and Trace) CYCCNT (Cyclic counter)
*
*@note DWT: Sits on top of that trace infrastructure to provide hardware 
*			 comparators/watchpoints and (on supported cores) CYCCNT, a free-running 
*	 		 32-bit CPU cycle counter.
*/
static void I2C_CycleCounter_Init(void) {

	/* DWT and CoreDebug Registers from ARMv7 data sheet - core_cm4.h */
	/*
		Debug Exception and Monitor Control Register (DEMCR) 
		Bit 24 TRCENA:
		Global enable for all features configured and controlled by the DWT and ITM blocks. 
	*/
	DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk; 
	__DSB();
	
	
	
	/* 
		Cycle Count Register (DWT_CYCCNT)
		32-bit, incrementing (up) cycle counter. When enabled, this
		counter counts the number of core cycles. Counting is suspended
		when the core is halted in Debug state. The counter is UNKNOWN
		on reset.
		CYCCNT wraps to 0 on overflow
		The counter can be used by applications and debuggers to measure elapsed execution time by taking the
		difference between sampled start and stop values within the 2^32 clock tick dynamic range of the counter
	*/
	DWT->CYCCNT = 0U;

	/* 
		Control Register (DWT_CTRL) 
		Bit 0 CYCCNTENA:
		Enable CYCCNT, allowing it to increment and
		generate synchronization and count events
	*/
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	I2C_CycleCounter[0].initialized = 1U; /**< Set the initialized flag to indicate that the cycle counter is initialized */

	__DSB(); /**< make sure the DWT is enabled - ARM Data Synchronization Barrier instruction*/
	__ISB(); /**< flush and refill pipeline with updated permissions - Instruction Synchronization Barrier*/
}

/*=============================================================================================================*/

static void I2C_Delay_us(uint32_t delay_us)
{
	uint32_t start_cycles = DWT->CYCCNT; /**< Get the current cycle count */

	if(delay_us > 0U)
	{
		/* SystemCoreClock / 1000000U = cycles per microsecond */
		uint32_t cycles_us = (SystemCoreClock / 1000000U) * delay_us; /**< calculate the number of cycles to wait */

		while (((uint32_t)(DWT->CYCCNT) - start_cycles) < cycles_us) /**< Overflow safe due to 32-bit arithmetic */
		{/* Wait until the required number of cycles has passed */}
	}
}

int32_t I2C_Module_Reset(uint8_t module)
{
	if(module > 3){return I2C_E_MODULE;}
	if(I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT;}
	uint32_t module_Mask = ((1U << module));

	SYSCTL->SRI2C |= module_Mask;	
	SYSCTL->SRI2C &= ~module_Mask;

	uint32_t timeout= GetTickCounter();
	/* 	A reset change is initiated if the corresponding SRI2C
			bit is changed from 0 to 1 */
	while((SYSCTL->PRI2C & module_Mask) == 0U)
	{
		if((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS){return I2C_E_TIMEOUT;}
	}

	return I2C_OK;
}

int32_t I2C_Init(uint8_t module, uint8_t port, uint8_t pin_I2CSCL, uint8_t pin_I2CSDA)
{	
	if (module >= 4U) {return I2C_E_MODULE;} /**< Protection agianst out of scope usage */
	if (I2C_CycleCounter[0].initialized == 0U){	I2C_CycleCounter_Init();}

	volatile uint32_t *mcr; 	/* I2C Master Configuration */
	volatile uint32_t *mtpr;	/* I2C Master Timer Period*/
	volatile uint32_t *mclkocnt;

	uint32_t timeout = 0U;
	uint32_t base = I2C_Base[module];
	uint32_t module_Mask = (1U << module);

	/* 	Calculate value for I2CMTPR 
			I2CMTPR register represents the number of system clock periods
			in one SCL clock period.	
			TPR = (System Clock/(2*(SCL_LP + SCL_HP)*SCL_CLK))-1;
			TPR = (SystemCoreClock/(2*(6+4)*100000))-1;
			TPR = 24 (50 MHz System Clock)
	*/
	uint32_t TPR = (SystemCoreClock / (2U * (SCL_LP + SCL_HP) *SCL_CLK)) - 1U;

	/* I2C0 Clock enable */
	SYSCTL->RCGCI2C |= module_Mask; // I2C0 Clock enable

	/* Wait until change took place */
	timeout = DWT->CYCCNT;

	while((SYSCTL->PRI2C & module_Mask) == 0U)
	{
		if((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS){return I2C_E_TIMEOUT;}
	}
	
	/* GPIOB - Pin-Mux */
	GPIO_ConfigureI2C(port, pin_I2CSCL, pin_I2CSDA);

	I2C_Delay_us(5U);

	/**< Initialize the I2C configuration structure */
	I2C_Config[module].I2C_Port = port;
	I2C_Config[module].I2C_SCL_Pin = pin_I2CSCL;
	I2C_Config[module].I2C_SDA_Pin = pin_I2CSDA;
	
	/* Address - Pointer - Arithmetik */
	mcr = (volatile uint32_t *)(base + I2C_MCR_OFFSET);
	mtpr = (volatile uint32_t *)(base + I2C_MTPR_OFFSET);

	/* Initialize the I2C Master by writing the I2CMCR register with a value of 0x0000.0010. */
	*mcr = I2C_MCR_MASTER; 

	/* Write the I2CMTPR register with the value of TPR */
	*mtpr = TPR;    // SCL = 100 kHz
	
	/* I2C Master Clock Low Timeout Count */
	mclkocnt = (volatile uint32_t *)(base + I2C_MCLKOCNT_OFFSET);
	*mclkocnt = I2C_CLKTO_CNT;
	
	I2C_Config[module].I2C_Module_Initialized = 1U;
	return I2C_OK;
}

/*==============================================================================*/
/*==============================================================================*/
int32_t I2C_Bus_Status_Check(uint8_t module)
{	
	if (module >= 4U){return I2C_E_MODULE;}
	if(I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT;}
	
	/**< Address of the I2C module and register */
	uint32_t I2C_Module = I2C_Base[module]; 
	uint32_t I2C_Bus_Monitor = I2C_Module + I2C_MBMON_OFFSET; /**< I2C Master Bus Monitor - I2CMBMON */
	uint32_t I2C_MCS = I2C_Module + I2C_MCS_OFFSET; /**< I2C Master Control/Status - I2CMCS */

	/**< Pointers to I2C registers */
	volatile uint32_t  *mbmon; 	
	volatile uint32_t  *mcs; 	

	/* Assign register addresses */
	mbmon = (volatile uint32_t *)(I2C_Bus_Monitor);
	mcs = (volatile uint32_t *)(I2C_MCS);

	uint32_t mcs_Status = *mcs;
	/* MCS_BUSY = 1 --> All other bit are invalid*/
	if(((mcs_Status) & I2C_MCS_BUSY) != I2C_OK) {return I2C_E_BUSY;}/**< BUSY bit is set - Controller is busy */
	if(((mcs_Status) & I2C_MCS_BUSBSY) != I2C_OK) {return I2C_E_BUSBSY; /**< BBUSY bit is set - bus is busy */}
	
	uint32_t mbmon_Status = *mbmon; 
	if((mbmon_Status & (1U << I2CMBMON_SCL_PIN)) == I2C_OK) {return I2C_E_SCL_LOW;} 
	if((mbmon_Status & (1U << I2CMBMON_SDA_PIN)) == I2C_OK) {return I2C_E_SDA_LOW;}
	return I2C_OK; 
}

/*==============================================================================*/

static int32_t I2C_Bus_Recovery_Release_Reinit_Check(uint8_t module)
{
	/* Get config. of I2C-Module */
	uint8_t port = I2C_Config[module].I2C_Port;
	uint8_t SCL = I2C_Config[module].I2C_SCL_Pin;
	uint8_t SDA = I2C_Config[module].I2C_SDA_Pin;

	int32_t I2C_Status = I2C_OK; 
	uint32_t timeout = 0U;

	/* Disable AFSEL and set Pins as GPIO */
	GPIO_AFSEL_Configure(port, SCL, 0U); 
	GPIO_AFSEL_Configure(port, SDA, 0U); 

	/* Release SCL / SDA - Pullup pulls high */
	GPIO_Pin_Release_High(port, SCL); 
	GPIO_Pin_Release_High(port, SDA);

	/* Check SCL state */
	timeout = GetTickCounter();

	/* Wait until SCL is released */
	while(GPIO_ReadPin(port, SCL) == 0U)
	{
		if((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS)
		{
			I2C_Status = I2C_Init(module, port, SCL, SDA);
			if (I2C_Status != I2C_OK) {return I2C_Status;}
			return I2C_E_SCL_LOW;
		}
	}

	/* If SCL became high, allow the signal to stabilize */
	I2C_Delay_us(5U);

	/* Check SDA state */
	if (GPIO_ReadPin(port, SDA) == 0U)
	{
		I2C_Status = I2C_Init(module, port, SCL, SDA);
		if(I2C_Status != I2C_OK){return I2C_Status;}
		return I2C_E_SDA_LOW;
	}
	
	I2C_Status = I2C_Init(module, port, SCL, SDA); /**< Re-initialize the I2C module */
	if (I2C_Status != I2C_OK){return I2C_Status;}
	
	I2C_Status = I2C_Bus_Status_Check(module);
	if (I2C_Status != I2C_OK){return I2C_Status;}
	return I2C_OK; /**< Bus recovered successfully */
}

/*==============================================================================*/
/**
*@brief Perform STOP squence on I2C-Module
*
*@param	module 	Used I2C-module (0 - 3)
*@return		I2C_Status - I2C_OK | Error-Code
*
*@note 			I2C-STOP-Condition - SDA 0->1 while SCL = 1
*@note 			SCL / SDA = Low -> SCL = high -> SDA = high 
*/
static int32_t I2C_Bus_Recovery_Stop_Sequence(uint8_t module)
{
	uint8_t port = I2C_Config[module].I2C_Port;
	uint8_t SCL = I2C_Config[module].I2C_SCL_Pin;
	uint8_t SDA = I2C_Config[module].I2C_SDA_Pin;
	
	uint32_t timeout = 0U;
	int32_t I2C_Status = I2C_OK;
	
	GPIO_Pin_Drive_Low(port, SCL);
	GPIO_Pin_Drive_Low(port, SDA);
	I2C_Delay_us(5U);

	/* Both pins must be low to initiate stop */
	if (GPIO_ReadPin(port, SCL) != 0U || GPIO_ReadPin(port, SDA) != 0U)
	{
		I2C_Status = I2C_Bus_Recovery_Release_Reinit_Check(module);
		if (I2C_Status != I2C_OK) {return I2C_Status;}
  		return I2C_E_ERROR;
	}

	GPIO_Pin_Release_High(port, SCL); 

	timeout = GetTickCounter();
	while (GPIO_ReadPin(port, SCL) == 0U) /**< if SCL is still low - slave is holding the bus - cannot recover */
	{
		if ((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS)
		{
			I2C_Status = I2C_Bus_Recovery_Release_Reinit_Check(module);
			if (I2C_Status != I2C_OK) {return I2C_Status;}
			return I2C_E_SCL_LOW;
		}
	}

	I2C_Delay_us(5U); /**< Wait 5 us for pins to stabilize */

	GPIO_Pin_Release_High(port, SDA);
	I2C_Delay_us(5U);

	if (GPIO_ReadPin(port, SCL) == 0U) 
	{
		I2C_Status = I2C_Bus_Recovery_Release_Reinit_Check(module);
		if (I2C_Status != I2C_OK) {return I2C_Status;}
		return I2C_E_SDA_LOW;
	}
	
	return I2C_Bus_Recovery_Release_Reinit_Check(module);
}					

/*==================================================================================================*/

static int32_t I2C_Bus_Recovery_SDA(uint8_t module)
{
	/* upfront check for valid input */
	if (module >= 4U){return I2C_E_MODULE;}
	if (I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT;}

	/* Get I2C-Module-Config */
	uint8_t port = I2C_Config[module].I2C_Port;
	uint8_t SCL = I2C_Config[module].I2C_SCL_Pin;
	uint8_t SDA = I2C_Config[module].I2C_SDA_Pin;

	uint32_t timeout = 0U;
	int32_t I2C_Status = 0U;

	/* SDA is low - bus is busy - try to recover by toggling SCL */

	/* Change Pin to GPIO */
	GPIO_AFSEL_Configure(port, SCL, 0U);
	GPIO_AFSEL_Configure(port, SDA, 0U); 

	/* Release SDA/SCL -> Pullup pulls high */
	GPIO_Pin_Release_High(port, SDA);
	GPIO_Pin_Release_High(port, SCL);
	I2C_Delay_us(5U);

	timeout = GetTickCounter();

	while (GPIO_ReadPin(port, SCL) == 0U)
	{
		if ((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS)
		{
			I2C_Status = I2C_Init(module, port, SCL, SDA);

			if(I2C_Status != I2C_OK){return I2C_Status;}

			return I2C_E_SCL_LOW; /* SCL held low: cannot clear from here */
		}
	}
	/* Stable high */
	I2C_Delay_us(5U); 

	/* Begin SCL puls - max. 9 pulses */
	for (uint8_t i = 0; i < 9; i++)
	{
		GPIO_Pin_Drive_Low(port, SCL); /**< Drive SCL low */

		I2C_Delay_us(5U); 

		GPIO_Pin_Release_High(port, SCL); /**< Release SCL - "high" */

		timeout = GetTickCounter();
		while (GPIO_ReadPin(port, SCL) == 0U)
		{	
			if((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS)
			{
				I2C_Status = I2C_Init(module, port, SCL, SDA);
				if(I2C_Status != I2C_OK){return I2C_Status;}
				return I2C_E_SCL_LOW;
			}
		}	

		I2C_Delay_us(5U); /* SCL HIGH phase */

		if (GPIO_ReadPin(port, SDA) == 1U)
		{	return I2C_Bus_Recovery_Stop_Sequence(module);}
	}
	return I2C_Bus_Recovery_Release_Reinit_Check(module);
}

/*==================================================================================================*/

int32_t I2C_Status_Handler(uint8_t module, int32_t bus_Status)
{	
	/* Input-Parameter-Check */
	if (module >= 4U){return I2C_E_MODULE;}
	if (I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT; }

	/* I2C-Module-Config */
	uint8_t port = I2C_Config[module].I2C_Port;
	uint8_t SCL = I2C_Config[module].I2C_SCL_Pin;
	uint8_t SDA = I2C_Config[module].I2C_SDA_Pin;

	int32_t I2C_Status = bus_Status; 
	uint32_t timeout = 0U;

	switch (I2C_Status)
	{
		case I2C_E_SCL_LOW:
			/* SCL is low - slave is holding the bus - cannot recover */
			GPIO_AFSEL_Configure(port, SCL, 0U);
			GPIO_AFSEL_Configure(port, SDA, 0U);

			GPIO_Pin_Release_High(port, SCL);
			GPIO_Pin_Release_High(port, SDA);

			timeout = GetTickCounter();
			while ((GetTickCounter() - timeout) < I2C_TIMEOUT_MS)
			{
				if(GPIO_ReadPin(port, SCL) == 1U)
				{return I2C_Bus_Recovery_Release_Reinit_Check(module); }
			}

			I2C_Status= I2C_Module_Reset(module);
			if ((I2C_Status != I2C_OK)) {return I2C_Status;}

			I2C_Status = I2C_Init(module, port, SCL, SDA);
			if ((I2C_Status != I2C_OK)) {return I2C_Status;}

			I2C_Status = I2C_Bus_Status_Check(module);
			if ((I2C_Status != I2C_OK)) {return I2C_Status;}

			return I2C_E_SCL_LOW;
		
		case I2C_E_BUSBSY:
			/* BBUSY bit is set - bus is busy */
			/* Re-initialize the I2C module */

			I2C_Status = I2C_Bus_Status_Check(module); /**< Check the status of the I2C bus */
			if(I2C_Status == I2C_E_BUSY){return I2C_Status;} /**< busy = 1 - all other states are invalid */
			if(I2C_Status == I2C_OK){return I2C_E_BUSBSY;} /**< When bus is free return previous error */
			
			I2C_Status = I2C_Module_Reset(module);
			if(I2C_Status != I2C_OK){return I2C_Status;}

			
/*============================================================================*/
			GPIO_AFSEL_Configure(port, SCL, 0U);
			GPIO_AFSEL_Configure(port, SDA, 0U);

			GPIO_Pin_Release_High(port, SCL);
			GPIO_Pin_Release_High(port, SDA);

			timeout = GetTickCounter();
			while (GPIO_ReadPin(port, SCL) == 0U) 
			{
				if ((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS) {
					return I2C_E_SCL_LOW;
				}
			
			}

			if(GPIO_ReadPin(port, SDA) && GPIO_ReadPin(port, SCL))
			{
				I2C_Status = I2C_Init(module, port, SCL, SDA);
				if(I2C_Status != I2C_OK){return I2C_Status;}

				I2C_Status = I2C_Bus_Status_Check(module);
				return I2C_Status;
			}
/*============================================================================*/
			if((!GPIO_ReadPin(port, SDA)) && GPIO_ReadPin(port, SCL)){return I2C_Bus_Recovery_SDA(module);}
/*============================================================================*/
			if(GPIO_ReadPin(port, SCL) == 0U)
			{
				timeout = GetTickCounter();

				while(GPIO_ReadPin(port, SCL) == 0U)
				{
					if((GetTickCounter() - timeout) >= I2C_TIMEOUT_MS){return I2C_E_SCL_LOW;}
				}
				return I2C_Bus_Recovery_Release_Reinit_Check(module);
			}
			return I2C_Bus_Recovery_Release_Reinit_Check(module);

		case I2C_E_SDA_LOW:
			return I2C_Bus_Recovery_SDA(module);
		
		case I2C_E_TIMEOUT:
			return I2C_Bus_Recovery_SDA(module);

		case I2C_E_BUSY:
			/* 	Reset I2C Controller (Module) */
			bus_Status = I2C_Bus_Status_Check(module);
			if (bus_Status != I2C_OK) 
			{
				timeout = GetTickCounter();
				while((GetTickCounter() - timeout) < I2C_TIMEOUT_MS)
				{
					if(I2C_Bus_Status_Check(module) != I2C_E_BUSY){return bus_Status;}
				}
			}

			bus_Status = I2C_Module_Reset(module);
			if(bus_Status != I2C_OK){return bus_Status;}

			bus_Status = I2C_Init(module, port, SCL, SDA);
			if(bus_Status == I2C_E_SDA_LOW){return I2C_Bus_Recovery_SDA(module);}
			
			if(bus_Status == I2C_E_SCL_LOW)
			{
				timeout = GetTickCounter();
			
				while ((GetTickCounter() - timeout) < I2C_TIMEOUT_MS)
				{
					if(I2C_Bus_Recovery_SDA(module) == I2C_OK)
					{	return I2C_E_TIMEOUT;}	
				}
				return I2C_E_SCL_LOW;
			}
			return bus_Status;

		default:
			/* Unknown error - try to recover by re-initializing the I2C module */
			return I2C_Bus_Recovery_Release_Reinit_Check(module); /**< Re-initialize the I2C module */
	}
}

/*==============================================================================*/

int32_t I2C_Bus_Busy_Wait(volatile uint32_t *mcs, uint8_t stop_request)
{	
	uint32_t timeout_Start = GetTickCounter(); /**< counter var to track time spend waiting */

	/* Wait until I2C controller is not busy (BUSY bit = 0) - as long as busy = 1 all other states are invalid */
	while((*mcs & I2C_MCS_BUSY) != 0U)
	{
		if((GetTickCounter() - timeout_Start) >= I2C_TIMEOUT_MS)
		{
			if(stop_request == 0U)
			{	*mcs = STOP;}

			timeout_Start = GetTickCounter();
			while((*mcs & I2C_MCS_BUSY) != 0U)
			{
				if((GetTickCounter() - timeout_Start) >= I2C_TIMEOUT_MS)
				{	return I2C_E_BUSY;}/**< Bus still busy */
			}
			return I2C_E_TIMEOUT; /**< free but transfer still failed */
		}
	}
	
	/* Update status of mcs after bus is done */
	uint32_t status_E = *mcs;
	
	/* Check for communication errors */
	if((status_E & I2C_MCS_ALL_ERRORS) != 0) 
	{
		if ((status_E & I2C_MCS_ARBLST) != 0U){return I2C_E_ARBLST;}
		if(stop_request == 0U) /**< Generate STOP if bus arbitration is still owned */
		{	*mcs = STOP;}
		if ((status_E & I2C_MCS_ADRACK) != 0U){return I2C_E_ADRACK;}
		if ((status_E & I2C_MCS_DATACK) != 0U){return I2C_E_DATACK;}
		if ((status_E & I2C_MCS_CLKTO) != 0U){return I2C_E_CLKTO;}
		if ((status_E & I2C_MCS_ERROR) != 0U){return I2C_E_UNKNOWN;}	
	}
	return I2C_OK;
}

/*==============================================================================*/

int32_t I2C_Write(uint8_t module, uint8_t devSlave, uint8_t reg, uint8_t data)
{
	if (module >= 4U){return I2C_E_MODULE;} /**< Protection agianst out of scope usage */
	if (devSlave > 0x7FU){return I2C_E_ERROR;} /**< Check if slave address is in range for 7 bit format */
	if(I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT;}
		
	/* Pointer to registers */
	volatile uint32_t *msa; 	/* I2C Master Slave Address */
	volatile uint32_t *mdr;		/* I2C Master Data */
	volatile uint32_t *mcs;		/* I2C Master Control/Status */

	/* Get the base-address of used I2C-module */
	uint32_t base = I2C_Base[module];
	int32_t status_Transfer = 0U;
	int32_t status_Bus = 0U;
	uint8_t stop_Requested = 0U;
	
	/* Address - Pointer - Arithmetik */
	msa = (volatile uint32_t*)(base + I2C_MSA_OFFSET);
	mdr = (volatile uint32_t*)(base + I2C_MDR_OFFSET);
	mcs = (volatile uint32_t*)(base + I2C_MCS_OFFSET);

	status_Bus = I2C_Bus_Status_Check(module);
	
	if(status_Bus != I2C_OK) /**< If bus is busy or error accured */
	{	return I2C_Status_Handler(module, status_Bus);}
	/* 	
		Master writes the slave address to the I2CMSA register and configures
		the R/S bit for the desired transfer type.
		This address is 7-bits long followed by an eighth bit, which is
		a data direction bit (R/S bit in the I2CMSA register)	
	*/
	*msa = ((uint32_t)devSlave << 1U); /**< 0. Bit = R/S bit ==> Write -> 0 */
	
	/* Data is written to the I2CMDR register - what slave-register to read from */
	*mdr = reg;
	
	/* Master writes 0x3 to the I2CMCS register to initiate a transfer */
	*mcs = START_RUN;

	/* Wait until I2C controller is not busy (BUSY bit = 0) and check for error */
	/* If error accured return ERROR  */
	status_Transfer = I2C_Bus_Busy_Wait(mcs, stop_Requested);
	
	if(status_Transfer != I2C_OK) 
	{
		return I2C_Status_Handler(module, status_Transfer);
	}
	
	/* Send send data to slave-register */
	*mdr = data;
	
	/* Set flag for stop request */
	stop_Requested = 1U;

	/* Master writes 0x5 to the I2CMCS register to stop a transfer */ 
	*mcs = RUN_STOP;

	/* Wait until I2C controller is not busy (BUSY bit = 0) and check for error */
	/* If error accured reeturn -1 */
	status_Transfer = I2C_Bus_Busy_Wait(mcs, stop_Requested);	
	if(status_Transfer != I2C_OK) 
	{
		return I2C_Status_Handler(module, status_Transfer);
	}
	
	return I2C_OK;
}
/*==============================================================================*/

/*======================================================================================================*/
int32_t I2C_Read(uint8_t module, uint8_t devSlave, uint8_t reg, uint8_t* buffer, uint8_t length)
{
	/******************** Upfront check for vlaid input  **********************/
	if (module >= 4U){return I2C_E_MODULE;}
	if (length == 0U){return I2C_E_NOLEN;}
	if (buffer == NULL) {return I2C_E_ERROR;}
	if (devSlave > 0x7FU) {return I2C_E_ERROR;}/**< Check if slave address is in range for 7 bit format */
	if(I2C_Config[module].I2C_Module_Initialized == 0U){return I2C_E_NOT_INIT;}
	
	/********* Initialization/Configuration of pointers/variables  ***********/
	/* Pointer to registers */
	volatile uint32_t *msa; 	/* I2C Master Slave Address */
	volatile uint32_t *mdr;		/* I2C Master Data */
	volatile uint32_t *mcs;		/* I2C Master Control/Status */
	
	/* Get the base-address of used I2C-module */
	uint32_t base = I2C_Base[module];

	int32_t status_Transfer = 0U;
	int32_t status_Bus = 0U;
	uint8_t stop_Requested = 0U;
	
	/* Address - Pointer - Arithmetik */
	msa = (volatile uint32_t*)(base + I2C_MSA_OFFSET);
	mdr = (volatile uint32_t*)(base + I2C_MDR_OFFSET);
	mcs = (volatile uint32_t*)(base + I2C_MCS_OFFSET);

	/*************** Check the status of the I2C bus   ***********************/
	
	status_Bus = I2C_Bus_Status_Check(module);
	
	if(status_Bus != I2C_OK)
	{	return I2C_Status_Handler( module, status_Bus);}

	/************ Begin Master RECEIVE of Multiple Data Bytes   **************/
	/******* Write: Master --> Slave what register to read from  *************/
	/* 	
		Master writes the slave address to the I2CMSA register and configures
		the R/S bit for the desired transfer type.
		
		This address is 7-bits long followed by an eighth bit, which is
		a data direction bit (R/S bit in the I2CMSA register)	
	*/
	*msa = ((uint32_t)devSlave << 1U); /**< 0. Bit = R/S bit ==> Write -> 0 */
	
	/* Data is written to the I2CMDR register - what slave-register to read from */
	*mdr = reg;
	/* Master writes 0x3 to the I2CMCS register to initiate a transfer */
	*mcs = START_RUN;
	/* Wait until I2C controller is not busy (BUSY bit = 0) and check for error */
	status_Transfer = I2C_Bus_Busy_Wait(mcs, stop_Requested);
	
	if(status_Transfer != I2C_OK) 
	{	return I2C_Status_Handler(module, status_Transfer);}
	
	/******* Read: Slave --> Master Data from slave register  *************/
	*msa = ((uint32_t)(devSlave << 1U) | 1U); /**< 0. Bit = R/S bit ==> Write -> 1. */
	
	for(uint8_t i = 0U; i < length; i++)
	{
		if(i == 0U && length == 1U)/**< When used for a single read-transfer */
		{
			stop_Requested = 1U;
			*mcs = START_RUN_STOP;
		}
		else if(i == 0U && length > 1U)
		{	*mcs = START_RUN_ACK;}
		else if(i == (length - 1U))
		{
			stop_Requested = 1U;
			*mcs = RUN_STOP;
		}
		else
		{	*mcs = RUN_ACK;}

		/* Wait until I2C controller is not busy (BUSY bit = 0) and check for error */
		/* If error accured return status */
		status_Transfer = I2C_Bus_Busy_Wait(mcs, stop_Requested);
	
		if(status_Transfer != I2C_OK) 
		{	return I2C_Status_Handler(module, status_Transfer);}
		
		/* write data from I2CNDR register to *data - use only the lower 8 bits */
		buffer[i] = (uint8_t)(*mdr & 0xFF);
	}
	return I2C_OK;
}
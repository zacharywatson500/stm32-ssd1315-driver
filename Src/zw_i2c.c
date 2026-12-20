/*
 * zw_i2c.c
 *
 *  Created on: Oct 21, 2026
 *      Author: zwlem
 */

#include "zw_i2c.h"
#include "stm32f4xx.h"
#include  <stddef.h>
#include  <stdint.h>
/* Important Bits in I2C->SR1 */

#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_ll_i2c.h"




#define I2C_CR1_EN           (1U <<  0)


/* ============================================================================
 * 1. STATE MACHINE DEFINITIONS
 * ============================================================================ */




//Global transaction context shared between main code and ISRs
volatile I2C_Transaction_t i2c_tx = {
		 .state      = I2C_STATE_IDLE,
		 .slave_addr = 0,
		 .buffer     = NULL,
		 .length     = 0,
		 .index      = 0
 };

 /* ============================================================================
  * 2. INTERRUPT INITIALIZATION (Call once during I2C1 setup)
  * ============================================================================ */

 void i2c1_interrupt_init(void)
 {
	 //Enable Event Interrupts (SB, ADDR, BTF, STOPF)
	 LL_I2C_EnableIT_EVT(I2C1);

	 //Enable Error Interrupts (AF/NACK, BERR, ARLO, OVR)
	 LL_I2C_EnableIT_ERR(I2C1);

	 // Note: We do NOT enable I2C_CR2_ITBUFEN (TXE/RXNE) yet.
	 // We enable ITBUFEN only during the DATA_TX state so TXE doesn't fire prematurely.

	 //Configure and Enable I2C1 Event Tinterrupt in the Cortex-M4 NVIC
	 NVIC_SetPriority(I2C1_EV_IRQn, 1);
	 NVIC_EnableIRQ(I2C1_EV_IRQn);

	 //Configure and enable I2C1 Error Interrupt in the Cortex-M4 NVIC
	 NVIC_SetPriority(I2C1_ER_IRQn, 1);
	 NVIC_EnableIRQ(I2C1_ER_IRQn);
 }

 /* ============================================================================
  * 3. ASYNCHRONOUS TRANSMIT ENTRY POINT (Non-blocking)
  * ============================================================================ */

 int i2c1_write_async(uint8_t saddr, uint8_t *data, uint16_t len)
 {
	 //1. Reject if the state machine is already running a transaction
	 if(i2c_tx.state != I2C_STATE_IDLE){
		 return -1;
	 }
	 //2. Reject if the hardware is till finishing a previous stop condition
	 if(LL_I2C_IsActiveFlag_BUSY(I2C1)){
		 return -2;
	 }

	 //3. Load transaction parameters into the shared global context
	 i2c_tx.slave_addr = saddr;               // Store 7-bit slave address
	 i2c_tx.buffer     = data;                // Point to caller's data buffer
	 i2c_tx.length     = len;                 // Total bytes to send
	 i2c_tx.index      = 0;                   // Start at byte 0
	 i2c_tx.state      = I2C_STATE_START_TX;  //Advance to Phase 1: Waiting for START

	 //4. Tell I2C1 hardware to generate a START condition on SDA/SCL.
	 //   Once hardware pulls SDA low while SCL is high, it sets SR1.SB = 1,
	 //   which immediately triggers I2C1_EV_IRQHandler.
	 LL_I2C_GenerateStartCondition(I2C1);

	 return 0; // Transaction successfully queued! CPU is free to do other work.
 }

 /* ============================================================================
  * 4. I2C1 EVENT INTERRUPT SERVICE ROUTINE (The State Machine Engine)
  * ============================================================================ */

 void I2C1_EV_IRQHandler(void){
	 //Take a snapshot of Status Register 1 (reading SR1 is also step 1 of clearing flags)
	 // uint32_t sr1 = I2C1->SR1;

	 switch (i2c_tx.state)
	 {

	 /* -----------------------------------------------------------------------------
	  * PHASE 1: START Condition Guaranteed (I2C_STATE_START_TX -> I2C_STATE_ADDR_TX
	  * -----------------------------------------------------------------------------*/

	 case I2C_STATE_START_TX:
	 	 //Verify that the Start Bit (SB) hardware flag actually caused this interrupt
	 	 if(LL_I2C_IsActiveFlag_SB(I2C1))
	 	 {

	 		 //Writing to DR combined with our prior read of SR1 clears the SB flag

	 		 LL_I2C_TransmitData8(I2C1, (uint8_t) i2c_tx.slave_addr << 1);

	 		 //Advance state machine: wait for slave to ACK its address
	 		 i2c_tx.state = I2C_STATE_ADDR_TX;
	 	 }
	 	 break;

	 /* ---------------------------------------------------------------------
	  * PHASE 2: Slave Address ACKed (I2C_STATE_ADDR_TX -> I2C_STATE_DATA_TX)
	  * ---------------------------------------------------------------------*/

	 case I2C_STATE_ADDR_TX:
		 //Check if the slave acknowledged the address (ADDR = 1)
		 // (If the slave NACKed, ADDR stays 0 and I2C1_ER_IRQHandler fires instead)

		 if(LL_I2C_IsActiveFlag_ADDR(I2C1))
		 {
			 // to clear ADDR, hardware requires reading SR1 (done at top of ISR)
			 // followed immediately by reading SR2
			 uint32_t sr2 = I2C1->SR2;
			 (void)sr2; // Suppress compiler "unused variable" warning

			 //Edge case: 0-length write (e.g. and address ping/probe)
			 if(i2c_tx.length == 0)
			 {
				 LL_I2C_GenerateStopCondition(I2C1);
				 i2c_tx.state = I2C_STATE_IDLE;
			 }
			 else
			 {
				 //Move to data transmission state
				 i2c_tx.state = I2C_STATE_DATA_TX;

				 //Enable Buffer Interupts so TXE = 1 triggers this
				 LL_I2C_EnableIT_BUF(I2C1);
			 }

		 }
		 break;

	/* ----------------------------------------------------------------
	 * PHASE 3: Streaming Data (I2C_STATE_ADDR_TX -> I2C_STATE_DATA_TX)
	 * --------------------------------------------------------------*/

	 case I2C_STATE_DATA_TX:
		 //TXE = 1 means the DR is ready and ready for the next
		 if(LL_I2C_IsActiveFlag_TXE(I2C1))
		 {
			 //Load the next byte from our buffer into the hardware Data

			 //Writing to DR clears the TXE flag
			 I2C1->DR = i2c_tx.buffer[i2c_tx.index];
			 i2c_tx.index++;


			 //Did we just load the final bye into DR?
			 if(i2c_tx.index >= i2c_tx.length)
			 {
				 // CRITICAL: Disable ITBUFEN right now!
				 // Why? As soon as the last byte moves from DR into the hardware shift
				 // register, TXE becomes 1 again while that final byte is still being
				 // clocked out on the wire. Disabling ITBUFEN prevents a TXE interrupt
				 // storm while we wait for BTF (Byte Transfer Finished).
				 LL_I2C_DisableIT_BUF(I2C1);

				 //Advance to final phase: wait for both DR and Shift Register to empty
				 i2c_tx.state = I2C_STATE_WAIT_BTF;

			 }
		 }
		 break;

	 /*  --------------------------------------------------------------------------------
	  *  Phase 4: Final Byte Clocked Out (I2C_STATE_WAIT_BTF -> I2C_STATE_IDLE)
	  *  --------------------------------------------------------------------------------*/

	 case I2C_STATE_WAIT_BTF:
		 // BTF = 1 means Both the Data Register (DR) and the internal shift Register
		 // are completely empty and the slave ACKed the final byte.

		 if(LL_I2C_IsActiveFlag_BTF(I2C1))
		 {
			 // Command hardware to generate a STOP condition on SDA/SCL.
			 // Reading SR1 followed by writing CR1.STOP clears the BTF flag.
			 LL_I2C_GenerateStopCondition(I2C1);

			 //Trnasaction complete! Return state machine to IDLE.
			 i2c_tx.state = I2C_STATE_IDLE;
		 }
		 break;

	 default:
		 //Safety catch: disable buffer interrupts if we enter an unexpected state
		 LL_I2C_DisableIT_BUF(I2C1);
		 break;


		 }


}

void I2C1_ER_IRQHandler(void)
{

	//1. Check for Acknowledge Failure
	if (LL_I2C_IsActiveFlag_AF(I2C1))
	{
		//Clear the AF flag by writing 0 to the AF bit in SR1
		LL_I2C_ClearFlag_AF(I2C1);

		//Release the bus by generating a STOP condition
		LL_I2C_GenerateStopCondition(I2C1);

	}

	//2. Check for Bus Error (BERR) - Misplaced START or STOP on the physical lines
	if(LL_I2C_IsActiveFlag_BERR(I2C1))
	{
		//Clear BERR flag by writing 0 to it
		LL_I2C_ClearFlag_BERR(I2C1);

		//Stop the transaction
		LL_I2C_GenerateStopCondition(I2C1);

	}

	//3. Check for Arbitration Lost (ARLO) - Another master took over the bus
	if(LL_I2C_IsActiveFlag_ARLO(I2C1))
	{
		//Clear ARLO flag by writing 0 to it (hardware automatically releases bus)
		LL_I2C_ClearFlag_ARLO(I2C1);
	}

	//4. Check for Overrun/Underrun
	if(LL_I2C_IsActiveFlag_OVR(I2C1))
	{
		//Clear OVR flag by writing 0 to it
		LL_I2C_ClearFlag_OVR(I2C1);
	}

	//Always make sure the TXE/RXNE buffer is shut off during an error
	LL_I2C_DisableIT_BUF(I2C1);

	//Record the transaction ended in an error
	// (The main loop can check for I2C_STATE_ERROR and reset it to I2C_STATE_IDLE)
	i2c_tx.state = I2C_STATE_ERROR;

}



void i2c_init(void)
{
	//Turn on the Bus for GPIOB
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);

	//Set Pin to Alternate Function Mode PB6 = SCL  PB7 = SDA
	LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_6, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_7, LL_GPIO_MODE_ALTERNATE);

	//Set Alternate Function to AF04
	LL_GPIO_SetAFPin_0_7(GPIOB, LL_GPIO_PIN_6, LL_GPIO_AF_4);
	LL_GPIO_SetAFPin_0_7(GPIOB, LL_GPIO_PIN_7, LL_GPIO_AF_4);

	//Set Pins to Open Drain
	LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_6, LL_GPIO_OUTPUT_OPENDRAIN);
	LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_7, LL_GPIO_OUTPUT_OPENDRAIN);

	//I don't know what to set the speed at
	LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_6, LL_GPIO_SPEED_FREQ_HIGH);
	LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_7, LL_GPIO_SPEED_FREQ_HIGH);

	//We want pull up for i2c
	LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_6, LL_GPIO_PULL_UP);
	LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_7, LL_GPIO_PULL_UP);

	//Allows us to config the I2C
	LL_I2C_Disable(I2C1);

	//Reset any I2C configs before making new ones
	LL_I2C_EnableReset(I2C1);
	LL_I2C_DisableReset(I2C1);

	//Arg 1: I2C1
	//Arg 2: APB1 bus clock in Hz (16000000 if using default 16 Mhz HSI clock)
	//Arg 3: Target I2C speed in Hz (100000 for 100 kHz Standard, or 400000 for fast OLED Displays)
	//Arg 4: Duty Cycle (LL_I2C-DUTYCYCYLE_2)
	LL_I2C_ConfigSpeed(I2C1, 16000000, 400000, LL_I2C_DUTYCYCLE_2);

	//Set mode to I2C (We are trying to make a Display interface)
	LL_I2C_SetMode(I2C1, LL_I2C_MODE_I2C);

	//Enable I2C
	LL_I2C_Enable(I2C1);

	//Set to receive ACK
	LL_I2C_AcknowledgeNextData(I2C1, LL_I2C_ACK);

	//Pre-defined function to enable interrupts
	i2c1_interrupt_init();

}


// In zw_i2c.c (and declare in zw_i2c.h)
uint32_t i2c1_is_bus_busy(void)
{
    return LL_I2C_IsActiveFlag_BUSY(I2C1);
}

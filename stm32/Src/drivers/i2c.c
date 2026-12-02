#include "i2c.h"
#include "systick.h"
#include "clock.h"

#define I2C1_CLOCK_SPEED      100000U

#define I2C_TIMEOUT_MS        10U

// Helper functions
static void i2c1_gpio_init(void);
static i2c_status_t i2c1_wait_sr1(uint32_t flag);
static i2c_status_t i2c1_wait_bus_free(void);
static void i2c1_clear_error(void);
static void i2c1_reset(void);

void i2c1_init(void) {

	// Configure PB8 (SCL) and PB9 (SDA) for I2C1
	i2c1_gpio_init();

	// Enable the I2C1 peripheral clock on APB1
	RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

	// Tell the I2C peripheral the APB1 clock frequency in MHz
	I2C1->CR2 &=~ I2C_CR2_FREQ;
	I2C1->CR2 |=  PCLK1_MHZ;

	// Select Standard Mode (up to 100 kHz)
	I2C1->CCR &=~ I2C_CCR_FS;
	// CCR = 16 MHz / (2 x 100 kHz) = 80
	I2C1->CCR &= ~I2C_CCR_CCR;
	I2C1->CCR |=  PCLK1_HZ / (2U * I2C1_CLOCK_SPEED);

	// Max rise time 1 us in Standard Mode: TRISE = 16 + 1 = 17
	I2C1->TRISE = PCLK1_MHZ + 1U;

	// Enable I2C1
	I2C1->CR1 |= I2C_CR1_PE;
}

i2c_status_t i2c1_write_register(uint8_t device_addr,uint8_t reg_addr, uint8_t data) {

	// Store the status returned by the I2C helper functions
	i2c_status_t status;

    // Wait until the I2C bus is free
	status = i2c1_wait_bus_free();
	if (status != I2C_OK) {
		return status;
	}

    // Generate START condition
	I2C1->CR1 |= I2C_CR1_START;
    // Wait until START has been generated
	status = i2c1_wait_sr1(I2C_SR1_SB);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send the 7-bit device address with the WRITE bit (0)
	I2C1->DR = (uint8_t)(device_addr << 1);
    // Wait until the slave acknowledges its address
	status = i2c1_wait_sr1(I2C_SR1_ADDR);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}
	// Clear ADDR flag (read SR1 then SR2)
	(void)(I2C1->SR1);
	(void)(I2C1->SR2);

    // Wait until the data register is ready
	status = i2c1_wait_sr1(I2C_SR1_TXE);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send the internal register address
	I2C1->DR = reg_addr;

    // Wait until the data register is ready
	status = i2c1_wait_sr1(I2C_SR1_TXE);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send the value to be written into the register
	I2C1->DR = data;

    // Wait until the byte transfer is completely finished
	status = i2c1_wait_sr1(I2C_SR1_BTF);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Generate STOP condition and release the bus
	I2C1->CR1 |= I2C_CR1_STOP;

	// Write transaction completed correctly
	return I2C_OK;
}

i2c_status_t i2c1_read_register(uint8_t device_addr, uint8_t reg_addr, uint8_t *data)
{
	// Store the status returned by the I2C helper functions
	i2c_status_t status;

    // Wait until the I2C bus is free
	status = i2c1_wait_bus_free();
	if (status != I2C_OK) {
		return status;
	}

    // Generate START condition
    I2C1->CR1 |= I2C_CR1_START;

    // Wait until START has been generated
	status = i2c1_wait_sr1(I2C_SR1_SB);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send device address with WRITE bit
    I2C1->DR = (uint8_t)(device_addr << 1);

    // Wait until slave acknowledges the address
	status = i2c1_wait_sr1(I2C_SR1_ADDR);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Clear ADDR flag
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    // Wait until data register is ready
	status = i2c1_wait_sr1(I2C_SR1_TXE);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send the internal register address
    I2C1->DR = reg_addr;

    // Wait until register address has fully transferred
	status = i2c1_wait_sr1(I2C_SR1_BTF);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Generate repeated START condition
    I2C1->CR1 |= I2C_CR1_START;

    // Wait until repeated START has been generated
	status = i2c1_wait_sr1(I2C_SR1_SB);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Send device address with READ bit
    I2C1->DR = (uint8_t)((device_addr << 1) | 1U);

    // Wait until slave acknowledges the address
	status = i2c1_wait_sr1(I2C_SR1_ADDR);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // One-byte read: disable ACK so this byte will be the last one
    I2C1->CR1 &=~ I2C_CR1_ACK;

    // Clear ADDR flag
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    // Generate STOP after the incoming byte
    I2C1->CR1 |= I2C_CR1_STOP;

    // Wait until received data is available
	status = i2c1_wait_sr1(I2C_SR1_RXNE);
	if (status != I2C_OK) {
		// Clear the transaction before returning the error
		i2c1_clear_error();
	    return status;
	}

    // Read received byte
    *data = (uint8_t)I2C1->DR;

    // Restore ACK for future receive operations
    I2C1->CR1 |= I2C_CR1_ACK;

    // Read transaction completed correctly
    return I2C_OK;
}

i2c_status_t i2c1_read_registers(uint8_t device_addr, uint8_t reg_addr,uint8_t *data,uint8_t length) {

	i2c_status_t status;
    uint8_t remaining = length;

    // 1, 2 and 3+ bytes are read differently
    if (length == 0U) {
        return I2C_BUS_ERROR;
    }

    if (length == 1U) {
        return i2c1_read_register(device_addr, reg_addr, data);
    }

    // Wait until the I2C bus is free
    status = i2c1_wait_bus_free();
    if (status != I2C_OK)
    {
        return status;
    }


    // Generate START condition
    I2C1->CR1 |= I2C_CR1_START;

    // Wait until START has been generated
    status = i2c1_wait_sr1(I2C_SR1_SB);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // Send the 7-bit device address with the WRITE bit (0)
    I2C1->DR = (uint8_t)(device_addr << 1);

    // Wait until the slave acknowledges its address
    status = i2c1_wait_sr1(I2C_SR1_ADDR);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }

    // Clear ADDR flag
    (void)I2C1->SR1;
    (void)I2C1->SR2;


    // Wait until the data register is ready
    status = i2c1_wait_sr1(I2C_SR1_TXE);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // Send the first register address
    I2C1->DR = reg_addr;

    // Wait until the register address has completely transferred
    status = i2c1_wait_sr1(I2C_SR1_BTF);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // Generate repeated START condition
    I2C1->CR1 |= I2C_CR1_START;

    // Wait until repeated START has been generated
    status = i2c1_wait_sr1(I2C_SR1_SB);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // Send the device address again, now with the READ bit (1)
    I2C1->DR = (uint8_t)((device_addr << 1) | 1U);

    // Wait until the slave acknowledges its address
    status = i2c1_wait_sr1(I2C_SR1_ADDR);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // 2 bytes: NACK on the 2nd byte
    if (length == 2U) {

        I2C1->CR1 &= ~I2C_CR1_ACK;
        I2C1->CR1 |=  I2C_CR1_POS;

        // Clear ADDR flag
        (void)I2C1->SR1;
        (void)I2C1->SR2;

        // Both bytes received
        status = i2c1_wait_sr1(I2C_SR1_BTF);
        if (status != I2C_OK) {
            i2c1_clear_error();
            return status;
        }

        I2C1->CR1 |= I2C_CR1_STOP;

        data[0] = (uint8_t)I2C1->DR;
        data[1] = (uint8_t)I2C1->DR;

        // Back to normal for the next transaction
        I2C1->CR1 &= ~I2C_CR1_POS;
        I2C1->CR1 |=  I2C_CR1_ACK;

        return I2C_OK;
    }

    // Enable ACK
    I2C1->CR1 |= I2C_CR1_ACK;

    // Clear ADDR flag
    (void)I2C1->SR1;
    (void)I2C1->SR2;


    // Read normally until 3 bytes are left
    while (remaining > 3U) {
        status = i2c1_wait_sr1(I2C_SR1_RXNE);

        if (status != I2C_OK) {
            i2c1_clear_error();
            return status;
        }

        // Store received byte and move to the next position
        *data = (uint8_t)I2C1->DR;
        data++;

        remaining--;
    }


    // 3 bytes left, wait until 2 are received
    status = i2c1_wait_sr1(I2C_SR1_BTF);

    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // NACK on the last byte
    I2C1->CR1 &=~ I2C_CR1_ACK;


    // Read the first of the final 3 bytes
    *data = (uint8_t)I2C1->DR;
    data++;
    remaining--;


    // STOP after the last byte
    I2C1->CR1 |= I2C_CR1_STOP;


    // Read the second of the final 3 bytes
    *data = (uint8_t)I2C1->DR;
    data++;
    remaining--;


    // Wait until the last byte is available
    status = i2c1_wait_sr1(I2C_SR1_RXNE);
    if (status != I2C_OK) {
        i2c1_clear_error();
        return status;
    }


    // Read the final byte
    *data = (uint8_t)I2C1->DR;
    remaining--;


    // Restore ACK for the next I2C read transaction
    I2C1->CR1 |= I2C_CR1_ACK;

    return I2C_OK;
}

// Check if a device answers at this address
i2c_status_t i2c1_probe(uint8_t device_addr) {

	i2c_status_t status;

    // Wait until the I2C bus is free
	status = i2c1_wait_bus_free();
	if (status != I2C_OK) {
		return status;
	}

    // Generate START condition
	I2C1->CR1 |= I2C_CR1_START;

    // Wait until START has been generated
	status = i2c1_wait_sr1(I2C_SR1_SB);
	if (status != I2C_OK) {
		i2c1_clear_error();
		return status;
	}

    // Send the 7-bit device address with the WRITE bit (0)
	I2C1->DR = (uint8_t)(device_addr << 1);

    // Wait for the ACK
	status = i2c1_wait_sr1(I2C_SR1_ADDR);
	if (status != I2C_OK) {
		i2c1_clear_error();
		return status;
	}

    // Clear ADDR flag
	(void)I2C1->SR1;
	(void)I2C1->SR2;

    // Generate STOP condition and release the bus
	I2C1->CR1 |= I2C_CR1_STOP;

	return I2C_OK;
}

// Helper functions

static void i2c1_gpio_init(void) {

	/* PB8/PB9 must use AF4 to connect the GPIO pins internally
	 * to the I2C1 peripheral.
	 */

	// Enabling clock for GPIOB
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

	// Set up PB8 to AF
	GPIOB->MODER &=~ GPIO_MODER_MODER8;
	GPIOB->MODER |=  GPIO_MODER_MODER8_1;

	// Set up AF to 4 for PB8
    GPIOB->AFR[1] &= ~GPIO_AFRH_AFSEL8;
    GPIOB->AFR[1] |=  GPIO_AFRH_AFSEL8_2;

	// Set up PB9 to AF
	GPIOB->MODER &=~ GPIO_MODER_MODER9;
	GPIOB->MODER |=  GPIO_MODER_MODER9_1;

	// Set up AF to 4 for PB9
    GPIOB->AFR[1] &= ~GPIO_AFRH_AFSEL9;
    GPIOB->AFR[1] |=  GPIO_AFRH_AFSEL9_2;

    // Set PB8 and PB9 to open drain
    GPIOB->OTYPER |= GPIO_OTYPER_OT8;
    GPIOB->OTYPER |= GPIO_OTYPER_OT9;

    // Set PB8 to pull-up
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPDR8;
    GPIOB->PUPDR |= GPIO_PUPDR_PUPDR8_0;

    // Set PB9 to pull up
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPDR9;
    GPIOB->PUPDR |= GPIO_PUPDR_PUPDR9_0;

    // Set PB8 to high speed
    GPIOB->OSPEEDR &=~ GPIO_OSPEEDR_OSPEED8;
    GPIOB->OSPEEDR |=  GPIO_OSPEEDR_OSPEED8_1;

    // Set PB9 to high speed
    GPIOB->OSPEEDR &=~ GPIO_OSPEEDR_OSPEED9;
    GPIOB->OSPEEDR |=  GPIO_OSPEEDR_OSPEED9_1;
}


// Wait for a flag in SR1 while checking for I2C errors
static i2c_status_t i2c1_wait_sr1(uint32_t flag) {

	// Save the starting time for the timeout
	uint32_t start = systick_millis();

	// Wait until the requested flag is set
	while (!(I2C1->SR1 & flag)) {

		// Check if a bus error happened
		if (I2C1->SR1 & I2C_SR1_BERR) {

			// Clear the bus error flag
			I2C1->SR1 &=~ I2C_SR1_BERR;

			return I2C_BUS_ERROR;
		}

		// Slave did not acknowledge
		if (I2C1->SR1 & I2C_SR1_AF) {

			// Clear the acknowledge failure flag
			I2C1->SR1 &= ~I2C_SR1_AF;

		    return I2C_NACK;
		}

		// Stop waiting if the requested flag takes too long
		if ((systick_millis() - start) >= I2C_TIMEOUT_MS) {

			return I2C_TIMEOUT;
		}
	}

	// Requested flag was received correctly
	return I2C_OK;
}


// Wait until the I2C bus is no longer busy
static i2c_status_t i2c1_wait_bus_free(void) {

	// Save the starting time for the timeout
	uint32_t start = systick_millis();

	// Wait while another I2C transaction is using the bus
	while (I2C1->SR2 & I2C_SR2_BUSY) {

		// Check if a bus error happened
		if (I2C1->SR1 & I2C_SR1_BERR) {

			// Clear the bus error flag
			I2C1->SR1 &=~ I2C_SR1_BERR;

			return I2C_BUS_ERROR;
		}

		// Stop waiting if the bus stays busy for too long
		if ((systick_millis() - start) >= I2C_TIMEOUT_MS) {

			i2c1_reset();
			return I2C_TIMEOUT;
		}
	}

	// Bus is free
	return I2C_OK;
}


// Clear the current I2C transaction after an error
static void i2c1_clear_error(void) {

	// Generate STOP if STM32 is still the I2C master
	if (I2C1->SR2 & I2C_SR2_MSL) {

		I2C1->CR1 |= I2C_CR1_STOP;
	}

	// Restore ACK and clear POS for future receive operations
	I2C1->CR1 |= I2C_CR1_ACK;
	I2C1->CR1 &= ~I2C_CR1_POS;

	// Clear acknowledge failure flag
	I2C1->SR1 &=~ I2C_SR1_AF;

	// Clear bus error flag
	I2C1->SR1 &=~ I2C_SR1_BERR;

}

// Reset I2C1 if the bus is still stuck
static void i2c1_reset(void) {
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    i2c1_init();
}

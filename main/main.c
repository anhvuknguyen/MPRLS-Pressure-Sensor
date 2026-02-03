#include <stdio.h>

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"


//Tutorial: https://www.youtube.com/watch?v=FDscfXLesjQ

//Settings
static const i2c_port_num_t i2c_port = -1;      //-1 so esp can detect it
static const gpio_num_t i2c_sda_pin = 21;
static const gpio_num_t i2c_scl_pin = 22;
static const uint8_t i2c_glitch_ignore_cnt = 7;
static const uint16_t MPRLS_pressure_addr = 0x18;   //found in datasheet: i2c address for sensor
//static const uint16_t tmp105_addr = 0x48;           //qemu temperature sensor used for testing
static const uint32_t scl_speed_hz = 100000;
static const uint32_t sleep_time_ms = 1000;         //delay for getting data

//Constants
//static const uint8_t reg_pressure = 0x00;

void app_main(void)
{
    esp_err_t esp_ret;                              //error catcher
    i2c_master_bus_handle_t i2c_bus;                //Handle for i2c bus
    i2c_master_dev_handle_t MPRLS_dev;             //Handle for i2c device attached to bus
    //uint8_t reg;                                    
    //uint8_t data[4];                                //buffer (two bytes that will hold data as we read it off bus) **four bytes for the MPRLS
    //int16_t pressure;                            //where we are going to store our data

    //Set i2c bus configuration
    i2c_master_bus_config_t bus_config = {          //Struct to configure i2c on the esp 
        .i2c_port = i2c_port,                       //(basically filling in the constants we had before)
        .sda_io_num = i2c_sda_pin,
        .scl_io_num = i2c_scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = i2c_glitch_ignore_cnt,
        .flags.enable_internal_pullup = true,       //enables pullup resistors in esp so we don't need to add our own
    };

    //Initialize i2c bus
    esp_ret = i2c_new_master_bus(&bus_config, &i2c_bus);    //gets return value from this func that checks if bus is ok
    if(esp_ret != ESP_OK){                                  //aborts if bus is not ok
        printf("Error: Failed to initialize I2C bus \r\n");
        abort();
    }

    //Define device and connect to bus
    i2c_device_config_t dev_config = {              //device config struct
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,      //7 bit address length
        .device_address = MPRLS_pressure_addr,
        .scl_speed_hz = scl_speed_hz,
    };

    //Initialize the i2c device on the bus
    esp_ret = i2c_master_bus_add_device(i2c_bus, &dev_config, &MPRLS_dev);     //creates a device on the bus (in software terms) pass in the bus we created, the device configuration, and the handle to the device
    if(esp_ret != ESP_OK){                                  //aborts if not ok
        printf("Error: Failed to initialize I2C device \r\n");
        abort();
    }

    //Superloop
    while(1){

        //Delay
        vTaskDelay(sleep_time_ms / portTICK_PERIOD_MS);

        //Send Command
        //Transmit sends a command from ESP to sensor to start
        //Arduino: i2c.write(self._buffer, end=3)
        uint8_t cmd[3] ={
            0xAA,
            0,
            0
        };
        ESP_ERROR_CHECK(
            i2c_master_transmit(MPRLS_dev,cmd,3,-1) //send cmd to sensor
        ); 
        
        //Poll until device is ready to send data
        //Arduino: while True:
        //              i2c.readinto(self._buffer, end=1)
        //              if not self.buffer[0] & 0x20:
        //                  break    
        uint8_t status;
        do{
            ESP_ERROR_CHECK(
                i2c_master_receive(MPRLS_dev, &status, 1, -1)
            );
        }while (status & 0x20);

        //Read Result after the 0x20 bit becomes 0 (busy = 0)
        uint8_t data[4];
        ESP_ERROR_CHECK(
            i2c_master_receive(MPRLS_dev, data, 4, -1)
        );

        //Check other status bits
        if (data[0] & 0x01) {
            ESP_LOGE("SENSOR", "Internal math saturation");
        }
        if (data[0] & 0x04) {
            ESP_LOGE("SENSOR", "Integrity failure");
        }

        //All is good, calculate the PSI
        uint32_t raw_psi = ((uint32_t)data[1] << 16) |
                       ((uint32_t)data[2] << 8)  |
                       (uint32_t)data[3];

    // Apply 10-90 calibration curve
        float psi = (raw_psi - 0x19999A) * (25.0f - 0.0f);
        psi /= (float)(0xE66666 - 0x19999A);
        psi += 0.0f;

        // Print with 2 decimal places
        printf("Pressure: %.2f psi\n", psi);
    }
}

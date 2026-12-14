#include "Common.h"
#include "GY-87.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static void UpdateAccelerationEvent(void *arg);
void loop(Gy87 &gy87);
uint8_t _loop = 0;



extern "C" void app_main(void)
{
    
    TaskHandle_t sensorTaskHandle;
    
    Gy87 gy87(GPIO_NUM_7, GPIO_NUM_6, GPIO_NUM_5);
    xTaskCreatePinnedToCore(UpdateAccelerationEvent, "UpdateAccelerationEvent", 5000, &gy87, 2, &sensorTaskHandle, 1);
    gy87.Initialice(sensorTaskHandle);
     
    while (true)
    {
        loop(gy87);
    };
}

static void UpdateAccelerationEvent(void *arg)
    {
        Gy87 *self = static_cast<Gy87 *>(arg);
        while (true)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            self->UpdateAcceleration();
        }
    }

void loop(Gy87 &gy87)
{

   // gy87.UpdateAcceleration();
    vTaskDelay(pdMS_TO_TICKS(10));

    if (_loop > 50)
    {
        printf("Grados N: %d \n", gy87.GetNPoleRadians());

        Vector3F gyro = gy87.GetGyro();

        printf("Gyro X: %.2f | Gyro  Y: %.2f | Gyro Z: %.2f \n", gyro.X, gyro.Y, gyro.Z);

        Vector3F acceleration = gy87.GetAcceleration();

        printf("V X: %f  | V Y: %f  | V Z: %f \n", acceleration.X, acceleration.Y, acceleration.Z);

        printf("Velocidad: %f m/s \n", gy87.GetLinearAcceleration());

        printf("Roll: %f \n", gy87.GetRoll());
        printf("Pitch: %f \n", gy87.GetPitch());

        printf("Cº: %f \n", gy87.GetTemprature());

        printf("hPa: %f \n", gy87.GetPresure());
        _loop = 0;
    }
    else
    {
        _loop++;
    }
}

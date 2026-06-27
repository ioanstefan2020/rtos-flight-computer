#include <stdio.h>
#include <string.h>
#include <math.h>

#include "imu_driver.h"
#include "kalman_filter.h"
#include "pid_controller.h"

// compile mockup if run locally on host pc
#ifdef MOCK_STM32
  #include <unistd.h>
  #include <stdlib.h>
  #include <pthread.h>
  
  typedef void* TaskHandle_t;
  typedef void* QueueHandle_t;
  typedef pthread_mutex_t* SemaphoreHandle_t;

  #define pdTRUE 1
  #define pdFALSE 0
  #define osDelay(x) usleep((x) * 1000)

  // simulate mutex using pthread mutex
  #define xSemaphoreCreateMutex() ({ pthread_mutex_t* m = malloc(sizeof(pthread_mutex_t)); pthread_mutex_init(m, NULL); m; })
  #define xSemaphoreTake(sem, to) (pthread_mutex_lock((pthread_mutex_t*)sem) == 0 ? pdTRUE : pdFALSE)
  #define xSemaphoreGive(sem) pthread_mutex_unlock((pthread_mutex_t*)sem)

  typedef struct {
      float roll;
      float pitch;
      float thrust_u;
  } TelemetryMsg_t;
  
  uint32_t SystemCoreClock = 168000000;
#else
  #include "stm32f4xx_hal.h"
  #include "FreeRTOS.h"
  #include "task.h"
  #include "queue.h"
  #include "semphr.h"
  
  typedef struct {
      float roll;
      float pitch;
      float thrust_u;
  } TelemetryMsg_t;
#endif

// global struct shared between tasks
typedef struct {
    float roll;
    float pitch;
    float yaw;
} Orientation_t;

Orientation_t current_orientation;
SemaphoreHandle_t orientation_mutex;
QueueHandle_t telemetry_queue;

// pid structs
PID_Controller_t roll_pid;
PID_Controller_t pitch_pid;

// kalman structs
Kalman_t roll_kalman;
Kalman_t pitch_kalman;

void IMU_Task(void* pvParameters);
void Control_Task(void* pvParameters);
void Telemetry_Task(void* pvParameters);

#ifdef MOCK_STM32
int main(void) {
    printf("starting stm32 simulator...\n");
    IMU_Init();
    
    PID_Init(&roll_pid, 1.5f, 0.05f, 0.4f, 10.0f, -100.0f, 100.0f, 0.1f);
    PID_Init(&pitch_pid, 1.5f, 0.05f, 0.4f, 10.0f, -100.0f, 100.0f, 0.1f);

    Kalman_Init(&roll_kalman);
    Kalman_Init(&pitch_kalman);

    orientation_mutex = xSemaphoreCreateMutex();

    pthread_t imu_thread, control_thread;
    printf("running threads...\n\n");
    pthread_create(&imu_thread, NULL, (void* (*)(void*))IMU_Task, NULL);
    pthread_create(&control_thread, NULL, (void* (*)(void*))Control_Task, NULL);

    // wait 5 seconds then close simulator
    usleep(5 * 1000 * 1000);
    printf("\nsimulation done!\n");
    return 0;
}
#endif

// task 1: read sensors, compute pitch/roll, run kalman filter (200hz)
void IMU_Task(void* pvParameters) {
    IMU_Calibration_t cal;
    IMU_Data_t raw_data;
    
    // stub calibration
    cal.ax_offset = 0; cal.ay_offset = 0; cal.az_offset = 0;
    cal.gx_offset = 0.02f; cal.gy_offset = -0.01f; cal.gz_offset = 0.005f;

    float dt = 0.005f; // 200hz -> 5ms

    while (1) {
        IMU_Read_Data(&raw_data, &cal);

        // simulated trajectory values for pc run
        #ifdef MOCK_STM32
        static float sim_time = 0.0f;
        sim_time += dt;
        raw_data.ax = sinf(sim_time) * 0.5f; 
        raw_data.ay = cosf(sim_time) * 0.3f;
        raw_data.az = 1.0f;
        raw_data.gx = cosf(sim_time) * 20.0f;
        raw_data.gy = -sinf(sim_time) * 15.0f;
        #endif

        // accel angles math
        float accel_roll = atan2f(raw_data.ay, raw_data.az) * 57.29578f;
        float accel_pitch = atan2f(-raw_data.ax, sqrtf(raw_data.ay * raw_data.ay + raw_data.az * raw_data.az)) * 57.29578f;

        // update kalman
        float filtered_roll = Kalman_Update(&roll_kalman, accel_roll, raw_data.gx, dt);
        float filtered_pitch = Kalman_Update(&pitch_kalman, accel_pitch, raw_data.gy, dt);

        // write to shared struct with mutex lock
        if (xSemaphoreTake(orientation_mutex, 10) == pdTRUE) {
            current_orientation.roll = filtered_roll;
            current_orientation.pitch = filtered_pitch;
            xSemaphoreGive(orientation_mutex);
        }

        osDelay(5);
    }
}

// task 2: run control loop (100hz)
void Control_Task(void* pvParameters) {
    float local_roll = 0.0f;
    float local_pitch = 0.0f;
    
    // targets
    float roll_setpoint = 0.0f;
    float pitch_setpoint = 0.0f;

    float dt = 0.01f; // 100hz -> 10ms

    while (1) {
        // read orientation safely
        if (xSemaphoreTake(orientation_mutex, 5) == pdTRUE) {
            local_roll = current_orientation.roll;
            local_pitch = current_orientation.pitch;
            xSemaphoreGive(orientation_mutex);
        }

        // compute pid
        float roll_control_u = PID_Compute(&roll_pid, roll_setpoint, local_roll, dt);
        float pitch_control_u = PID_Compute(&pitch_pid, pitch_setpoint, local_pitch, dt);

        // apply to motor register
        #ifdef MOCK_STM32
        printf("roll: %.2f | pitch: %.2f | u_r: %.2f | u_p: %.2f\n", 
                local_roll, local_pitch, roll_control_u, pitch_control_u);
        #else
        // __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(1000 + roll_control_u));
        #endif

        osDelay(10);
    }
}

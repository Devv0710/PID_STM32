/*
 * app_main.c
 *
 *  Created on: Oct 18, 2025
 *      Author: Devv
 */
#include "main.h"
#include <string.h> // Necesario para strlen
#include <stdlib.h>

#define PULSES_PER_REVOLUTION 14
#define VOLTAJE_MAX 3.3

// delarar `extern` variables generadas por CubeMX aqui.
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim1;

char mensaje[] = "Hola desde mi Nucleo F401RE!\r\n";
float duty_cycle = 0.1;

float t = 0.0; // Instante actual en segundos
const int dt_us = 2000; //Tiempo en micro segundos
float dt = dt_us * 0.000001; //Tiempo en segundos
double angulo = 0.0; //Angulo de salida
double anguloAnterior = 0.0; //Angulo de salida anterior
double r = 0.0; // Ratio de revolucion por pulso entrada
double n = 0.0; // Ratio de la reduccion
double R = 0.0; // Ratio de revolusion por pulso de salida
double velocidad = 0.0; // Velocidad angular (angulos por segundo)
double velocidadFiltrada = 0.0; //Velocidad filtrada
double alpha = 0.5;
double anguloObjetivo = 0.0;
volatile int pulsos = 0;  //Contador de pulsos del encoder.
unsigned long inicio = 0; //Instante de inicio de ciclo
unsigned long fin = 0; //Instante de fin de ciclo

double kp = 0.5;  //Constante Proporcional
double ki = 0.5;  //Constante Integral
double kd = 0.1;  //Constante Derivativa
double error = 0.0;  //Error
volatile double integralError = 0.0; //Integral del error
double derivadaError = 0.0;  //Derivada del error
double pid = 0.0;  //Salida del control PID
double voltaje = 0.0;
int pwm = 0;

int i = 0;

char bufferRx[3];
#define BUFFER_SIZE sizeof(bufferRx)

void analogWrite(TIM_HandleTypeDef *htim, int value, uint32_t channel);
void init_PWM(TIM_HandleTypeDef *htim);
void init_UART(UART_HandleTypeDef *huart);
void initializeValues();
double doubleConstrain(double value, double lower_bound, double upper_bound);

void app_main() {

	initializeValues();
	init_PWM(&htim2);
	init_UART(&huart2);
	HAL_TIM_Base_Start_IT(&htim1);
//	float pwm_duty = 0.0f;
	while (1) {
		/*		HAL_UART_Transmit(&huart2, (uint8_t*) mensaje, strlen(mensaje),
		 HAL_MAX_DELAY);
		 HAL_Delay(1000);*/
		/*
		 for (pwm_duty = 0.0f; pwm_duty < 1.0f; pwm_duty += 0.01f) {
		 analogWrite(&htim2, pwm_duty, TIM_CHANNEL_1);
		 HAL_Delay(100);
		 }

		 for (pwm_duty = 1.0f; pwm_duty >= 0.0f; pwm_duty -= 0.01f) {
		 analogWrite(&htim2, pwm_duty, TIM_CHANNEL_1);
		 HAL_Delay(100);
		 }
		 */
	}

}
//Interrupcion cada 2000us
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim == &htim1) {
		t = i * dt;
		// 1. Lectura del Sensor (Feedback)
		angulo = R * pulsos;
		// 2. Cálculo de Estado
		velocidad = (angulo - anguloAnterior) / dt;
		velocidadFiltrada = (velocidad * alpha)
				+ (velocidadFiltrada * (1 - alpha));
		// 3. Cálculo del Error
		error = anguloObjetivo - angulo;
		integralError += error * dt;
		derivadaError = -velocidad;
		// 4. Cálculo de la Salida del PID
		pid = (kp * error) + (ki * integralError) + (kd * derivadaError);
		// 5. Saturación de la Salida
		voltaje = doubleConstrain(pid, -VOLTAJE_MAX, VOLTAJE_MAX);
		// 6. Mapeo de Voltaje a PWM para el Driver (H-Bridge)

		pwm = voltaje * (255.0 / VOLTAJE_MAX);

		if (pwm >= 0) {
			analogWrite(&htim2, pwm, TIM_CHANNEL_1);
			analogWrite(&htim2, 0, TIM_CHANNEL_2);
		} else {

			analogWrite(&htim2, 0, TIM_CHANNEL_1);
			analogWrite(&htim2, -pwm, TIM_CHANNEL_2);
		}

		// 7. Actualización de estado para el siguiente ciclo
		anguloAnterior = angulo;

//		Serial.print(angulo); //Angulo del motor
//		Serial.print(",");
//		Serial.println(anguloObjetivo); //Angulo objetivo

		i++;
		// 8. Espera Activa Segura (a prueba de desbordamiento del timer)

		fin = __HAL_TIM_GET_COUNTER(&htim1);
	}
}

//CALLBACK DE INTERRUPCION POR UART
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART2) {

		bufferRx[BUFFER_SIZE - 1] = '\0';
		anguloObjetivo = atof(bufferRx);
		HAL_UART_Transmit(&huart2, (uint8_t*) bufferRx, BUFFER_SIZE, 100);
		integralError = 0.0; // Reinicia el integral en cada nuevo setpoint
		//reactivar la escucha
		HAL_UART_Receive_DMA(&huart2, (uint8_t*) bufferRx, BUFFER_SIZE);

	}
}

void init_PWM(TIM_HandleTypeDef *htim) {
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_2);
	analogWrite(htim, 0, TIM_CHANNEL_1);
	analogWrite(htim, 0, TIM_CHANNEL_2);

}
void init_UART(UART_HandleTypeDef *huart) {
	HAL_UART_Receive_DMA(&huart2, (uint8_t*) bufferRx, BUFFER_SIZE);

}

void analogWrite(TIM_HandleTypeDef *htim, int value, uint32_t channel) {
	if (value < 0) {
		value = 0;
	}
	if (value > 255) {
		value = 255;
	}

	uint32_t timer_period = __HAL_TIM_GET_AUTORELOAD(htim);
//	uint32_t pulse_value = (uint32_t) ((timer_period + 1) * pwm_duty_cycle);
	uint32_t pulse_value = (uint32_t) ((value / 255) * (timer_period + 1));
	switch (channel) {
	case TIM_CHANNEL_1:
		__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, pulse_value);

		break;
	case TIM_CHANNEL_2:
		__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, pulse_value);

		break;
	}

}

void initializeValues() {
	r = 360.0 / PULSES_PER_REVOLUTION;
	n = 1.0 / 298;
//	n = 1.0 / 50;
	R = r * n;

}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	switch (GPIO_Pin) {
	case ENCODER_A_Pin:

		int value1 = HAL_GPIO_ReadPin(ENCODER_B_GPIO_Port, ENCODER_B_Pin);

		if (value1 == GPIO_PIN_RESET) {
			pulsos++;
		} else {
			pulsos--;
		}

		break;

	case ENCODER_B_Pin:
		int value2 = HAL_GPIO_ReadPin(ENCODER_A_GPIO_Port, ENCODER_A_Pin);

		if (value2 == GPIO_PIN_RESET) {
			pulsos--;
		} else {
			pulsos++;
		}
		break;
	}

}

double doubleConstrain(double value, double lower_bound, double upper_bound) {
	if (value > lower_bound && value < upper_bound) {
		return value;
	} else if (value <= lower_bound) {
		return lower_bound;
	} else if (value >= upper_bound) {
		return upper_bound;
	}
	return 0.0;
}


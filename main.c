#include <stdint.h>

/* Base Register STM32F103C8 (Standalone - tanpa CMSIS) */
#define RCC_BASE        0x40021000UL
#define GPIOA_BASE      0x40010800UL
#define GPIOB_BASE      0x40010C00UL
#define GPIOC_BASE      0x40011000UL
#define AFIO_BASE       0x40010000UL
#define EXTI_BASE       0x40010400UL
#define TIM2_BASE       0x40000000UL
#define I2C1_BASE       0x40005400UL
#define STK_BASE        0xE000E010UL
#define NVIC_ISER0      (*(volatile uint32_t *)0xE000E100UL)

#define RCC_APB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x18UL))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x1CUL))

#define GPIOA_CRL       (*(volatile uint32_t *)(GPIOA_BASE + 0x00UL))
#define GPIOA_BSRR      (*(volatile uint32_t *)(GPIOA_BASE + 0x10UL))

#define GPIOB_CRL       (*(volatile uint32_t *)(GPIOB_BASE + 0x00UL))
#define GPIOB_CRH       (*(volatile uint32_t *)(GPIOB_BASE + 0x04UL))
#define GPIOB_IDR       (*(volatile uint32_t *)(GPIOB_BASE + 0x08UL))
#define GPIOB_ODR       (*(volatile uint32_t *)(GPIOB_BASE + 0x0CUL))
#define GPIOB_BSRR      (*(volatile uint32_t *)(GPIOB_BASE + 0x10UL))

#define GPIOC_CRH       (*(volatile uint32_t *)(GPIOC_BASE + 0x04UL))
#define GPIOC_ODR       (*(volatile uint32_t *)(GPIOC_BASE + 0x0CUL))

#define AFIO_MAPR       (*(volatile uint32_t *)(AFIO_BASE + 0x04UL))
#define AFIO_EXTICR2    (*(volatile uint32_t *)(AFIO_BASE + 0x0CUL))
#define EXTI_IMR        (*(volatile uint32_t *)(EXTI_BASE + 0x00UL))
#define EXTI_RTSR       (*(volatile uint32_t *)(EXTI_BASE + 0x08UL))
#define EXTI_PR         (*(volatile uint32_t *)(EXTI_BASE + 0x14UL))

#define TIM2_CR1        (*(volatile uint32_t *)(TIM2_BASE + 0x00UL))
#define TIM2_CCMR1      (*(volatile uint32_t *)(TIM2_BASE + 0x18UL))
#define TIM2_CCER       (*(volatile uint32_t *)(TIM2_BASE + 0x20UL))
#define TIM2_PSC        (*(volatile uint32_t *)(TIM2_BASE + 0x28UL))
#define TIM2_ARR        (*(volatile uint32_t *)(TIM2_BASE + 0x2CUL))
#define TIM2_CCR1       (*(volatile uint32_t *)(TIM2_BASE + 0x34UL))

#define I2C1_CR1        (*(volatile uint32_t *)(I2C1_BASE + 0x00UL))
#define I2C1_CR2        (*(volatile uint32_t *)(I2C1_BASE + 0x04UL))
#define I2C1_DR         (*(volatile uint32_t *)(I2C1_BASE + 0x10UL))
#define I2C1_SR1        (*(volatile uint32_t *)(I2C1_BASE + 0x14UL))
#define I2C1_SR2        (*(volatile uint32_t *)(I2C1_BASE + 0x18UL))
#define I2C1_CCR        (*(volatile uint32_t *)(I2C1_BASE + 0x1CUL))
#define I2C1_TRISE      (*(volatile uint32_t *)(I2C1_BASE + 0x20UL))

#define STK_CTRL        (*(volatile uint32_t *)(STK_BASE + 0x00UL))
#define STK_LOAD        (*(volatile uint32_t *)(STK_BASE + 0x04UL))
#define STK_VAL         (*(volatile uint32_t *)(STK_BASE + 0x08UL))

volatile uint32_t msTicks = 0;
volatile uint32_t pulseCount = 0;
uint8_t bh1750_addr = (0x23 << 1);

/* Status posisi tirai: 0 = belum diketahui, 1 = sudah BUKA (di limit), -1 = sudah TUTUP (di limit) */
int statusPosisi = 0;
int sedangGerak  = 0;        // 0 = diam, 1 = sedang buka, -1 = sedang tutup
uint32_t waktuMulaiGerak = 0;

/* Ambang cahaya (Lux) & Durasi Limit Virtual */
const float L_BUKA           = 120.0f; // Terang -> LED Hijau & Buka tirai
const float L_TUTUP          = 30.0f;  // Gelap  -> LED Merah & Tutup tirai
const uint32_t DURASI_LIMIT  = 2500;   // 2,5 detik jalan lalu otomatis STOP

/* Parameter PID */
float Kp = 2.0f;
float Ki = 0.05f;
float Kd = 0.8f;
const uint32_t TARGET_PULSA = 1000;
float integralError = 0.0f;
float prevError     = 0.0f;

void SysTick_Handler(void) {
    msTicks++;
}

static void delay_ms(uint32_t ms) {
    uint32_t start = msTicks;
    while ((msTicks - start) < ms);
}

/* Interrupt Hall Sensor di PB5 (EXTI5) */
void EXTI9_5_IRQHandler(void) {
    if (EXTI_PR & (1UL << 5)) {
        EXTI_PR = (1UL << 5);
        pulseCount++;
    }
}

static void System_Init(void) {
    /* SysTick 1 ms @ 8 MHz HSI */
    STK_LOAD = 8000 - 1;
    STK_VAL  = 0;
    STK_CTRL = (1 << 2) | (1 << 1) | (1 << 0);

    RCC_APB2ENR |= (1 << 0) | (1 << 2) | (1 << 3) | (1 << 4); // AFIO, IOPA, IOPB, IOPC
    RCC_APB1ENR |= (1 << 0) | (1 << 21);                      // TIM2, I2C1

    /* Remap I2C1 ke PB8 (SCL) dan PB9 (SDA) */
    AFIO_MAPR |= (1UL << 1); // I2C1_REMAP = 1

    /* PC13: LED onboard (Output Push-Pull 2MHz) */
    GPIOC_CRH &= ~(0xFUL << 20);
    GPIOC_CRH |=  (0x2UL << 20);

    /* PA0=AF_PP(PWM ENA), PA1=OUT_PP(IN1), PA2=OUT_PP(IN2) */
    GPIOA_CRL &= ~(0xFFFUL << 0);
    GPIOA_CRL |=  (0xBUL << 0) | (0x2UL << 4) | (0x2UL << 8);

    /* PB0=IN_PU(LIM_TUTUP), PB1=OUT_PP(LED_BUKA), PB5=IN_PU(HALL) */
    GPIOB_CRL &= ~((0xFUL << 0) | (0xFUL << 4) | (0xFUL << 20));
    GPIOB_CRL |=  ((0x8UL << 0) | (0x2UL << 4) | (0x8UL << 20));

    /* PB8=SCL, PB9=SDA (AF_OD I2C1 remap), PB10=OUT_PP(LED_TUTUP), PB11=IN_PU(LIM_BUKA) */
    GPIOB_CRH &= ~((0xFUL << 0) | (0xFUL << 4) | (0xFUL << 8) | (0xFUL << 12));
    GPIOB_CRH |=  ((0xFUL << 0) | (0xFUL << 4) | (0x2UL << 8) | (0x8UL << 12));

    /* Internal pull-up aktif untuk PB0, PB5, PB11 */
    GPIOB_ODR |= (1UL << 0) | (1UL << 5) | (1UL << 11);

    /* EXTI5 -> PB5 (AFIO_EXTICR2 bit [7:4] = 0b0001) */
    AFIO_EXTICR2 &= ~(0xFUL << 4);
    AFIO_EXTICR2 |=  (0x1UL << 4);
    EXTI_IMR  |= (1UL << 5);
    EXTI_RTSR |= (1UL << 5);
    NVIC_ISER0 |= (1UL << 23); // EXTI9_5_IRQn

    /* TIM2 PWM PA0 (1 kHz @ 8 MHz) */
    TIM2_PSC   = 7;
    TIM2_ARR   = 999;
    TIM2_CCMR1 |= (6UL << 4) | (1UL << 3);
    TIM2_CCER  |= (1UL << 0);
    TIM2_CCR1   = 0;
    TIM2_CR1   |= (1UL << 0);

    /* I2C1 (100 kHz @ 8 MHz) */
    I2C1_CR2   = 8;
    I2C1_CCR   = 40;
    I2C1_TRISE = 9;
    I2C1_CR1  |= (1UL << 0);
}

static uint8_t I2C_WaitFlag(volatile uint32_t *reg, uint32_t mask, uint32_t timeout_ms) {
    uint32_t start = msTicks;
    while (!(*reg & mask)) {
        if ((msTicks - start) > timeout_ms) return 0;
    }
    return 1;
}

static uint8_t BH1750_SendCmd(uint8_t addr, uint8_t cmd) {
    I2C1_CR1 |= (1UL << 8); // START
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 0), 20)) { I2C1_CR1 |= (1UL << 9); return 0; }
    I2C1_DR = addr;
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 1), 20)) { I2C1_SR1 &= ~(1UL << 10); I2C1_CR1 |= (1UL << 9); return 0; }
    (void)I2C1_SR2;
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 7), 20)) { I2C1_CR1 |= (1UL << 9); return 0; }
    I2C1_DR = cmd;
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 2), 20)) { I2C1_CR1 |= (1UL << 9); return 0; }
    I2C1_CR1 |= (1UL << 9); // STOP
    return 1;
}

static uint8_t BH1750_Init(void) {
    if (BH1750_SendCmd((0x23 << 1), 0x01)) {
        bh1750_addr = (0x23 << 1);
    } else if (BH1750_SendCmd((0x5C << 1), 0x01)) {
        bh1750_addr = (0x5C << 1);
    } else {
        return 0;
    }
    delay_ms(10);
    if (!BH1750_SendCmd(bh1750_addr, 0x10)) return 0;
    delay_ms(180);
    return 1;
}

static float BH1750_ReadLux(void) {
    I2C1_CR1 |= (1UL << 10); // ACK
    I2C1_CR1 |= (1UL << 8);  // START
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 0), 20)) { I2C1_CR1 |= (1UL << 9); return -1.0f; }
    I2C1_DR = bh1750_addr | 1;
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 1), 20)) { I2C1_SR1 &= ~(1UL << 10); I2C1_CR1 |= (1UL << 9); return -1.0f; }
    (void)I2C1_SR2;

    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 6), 20)) { I2C1_CR1 |= (1UL << 9); return -1.0f; }
    uint8_t hi = (uint8_t)I2C1_DR;
    I2C1_CR1 &= ~(1UL << 10); // NACK
    I2C1_CR1 |= (1UL << 9);   // STOP
    if (!I2C_WaitFlag(&I2C1_SR1, (1UL << 6), 20)) { return -1.0f; }
    uint8_t lo = (uint8_t)I2C1_DR;

    return (float)(((uint16_t)hi << 8) | lo) / 1.2f;
}

static void gerakkanMotor(int arah, uint16_t pwm) {
    if (arah == 1) { // BUKA (Terang) -> LED Hijau PB1 ON
        GPIOA_BSRR = (1UL << 1) | (1UL << (2 + 16));
        GPIOB_BSRR = (1UL << 1) | (1UL << (10 + 16));
        TIM2_CCR1 = pwm;
    } else if (arah == -1) { // TUTUP (Gelap) -> LED Merah PB10 ON
        GPIOA_BSRR = (1UL << (1 + 16)) | (1UL << 2);
        GPIOB_BSRR = (1UL << (1 + 16)) | (1UL << 10);
        TIM2_CCR1 = pwm;
    } else { // BERHENTI
        GPIOA_BSRR = (1UL << (1 + 16)) | (1UL << (2 + 16));
        GPIOB_BSRR = (1UL << (1 + 16)) | (1UL << (10 + 16));
        TIM2_CCR1 = 0;
    }
}

/* Fungsi Perhitungan PID */
static uint16_t hitungPWM_PID(uint32_t setpoint, uint32_t aktual, float dt) {
    float error = (float)((int32_t)setpoint - (int32_t)aktual);
    if (error < 0.0f) error = 0.0f;

    integralError += error * dt;
    if (integralError > 500.0f) integralError = 500.0f;

    float derivative = (error - prevError) / dt;
    prevError = error;

    float output = (Kp * error) + (Ki * integralError) + (Kd * derivative);

    /* Batasi PWM antara 700 (agar kuat mulai berputar) dan 999 */
    if (output < 700.0f) output = 700.0f;
    if (output > 999.0f) output = 999.0f;

    return (uint16_t)output;
}

static void kedipError(void) {
    for (int i = 0; i < 3; i++) {
        GPIOC_ODR &= ~(1UL << 13);
        delay_ms(50);
        GPIOC_ODR |= (1UL << 13);
        delay_ms(50);
    }
}

int main(void) {
    System_Init();
    gerakkanMotor(0, 0);

    uint8_t sensorOK = BH1750_Init();

    while (1) {
        if (!sensorOK) {
            kedipError();
            gerakkanMotor(0, 0);
            sedangGerak = 0;
            sensorOK = BH1750_Init();
            delay_ms(300);
            continue;
        }

        uint8_t limTutupDitekan = !(GPIOB_IDR & (1UL << 0));
        uint8_t limBukaDitekan  = !(GPIOB_IDR & (1UL << 11));
        float lux = BH1750_ReadLux();

        if (lux < 0.0f) {
            sensorOK = 0;
            sedangGerak = 0;
            gerakkanMotor(0, 0);
            continue;
        }

        /* BH1750 normal -> kedip PC13 pelan */
        GPIOC_ODR ^= (1UL << 13);

        /* Tentukan perintah baru kalau belum berada di limit tujuan */
        if (lux > L_BUKA && statusPosisi != 1 && sedangGerak != 1) {
            sedangGerak = 1;
            waktuMulaiGerak = msTicks;
            pulseCount = 0;
            integralError = 0.0f;
            prevError = (float)TARGET_PULSA;
            uint16_t pwm = hitungPWM_PID(TARGET_PULSA, pulseCount, 0.1f);
            gerakkanMotor(1, pwm);
        } else if (lux < L_TUTUP && statusPosisi != -1 && sedangGerak != -1) {
            sedangGerak = -1;
            waktuMulaiGerak = msTicks;
            pulseCount = 0;
            integralError = 0.0f;
            prevError = (float)TARGET_PULSA;
            uint16_t pwm = hitungPWM_PID(TARGET_PULSA, pulseCount, 0.1f);
            gerakkanMotor(-1, pwm);
        }

        /* Update kecepatan motor dengan PID selama sedang bergerak */
        if (sedangGerak == 1) {
            if (((msTicks - waktuMulaiGerak) >= DURASI_LIMIT) || limBukaDitekan || (pulseCount >= TARGET_PULSA)) {
                gerakkanMotor(0, 0);
                sedangGerak = 0;
                statusPosisi = 1; // Sudah di limit BUKA
            } else {
                uint16_t pwm = hitungPWM_PID(TARGET_PULSA, pulseCount, 0.1f);
                gerakkanMotor(1, pwm);
            }
        } else if (sedangGerak == -1) {
            if (((msTicks - waktuMulaiGerak) >= DURASI_LIMIT) || limTutupDitekan || (pulseCount >= TARGET_PULSA)) {
                gerakkanMotor(0, 0);
                sedangGerak = 0;
                statusPosisi = -1; // Sudah di limit TUTUP
            } else {
                uint16_t pwm = hitungPWM_PID(TARGET_PULSA, pulseCount, 0.1f);
                gerakkanMotor(-1, pwm);
            }
        }

        delay_ms(100);
    }
}

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/* ===================== DEFINISI ALAMAT REGISTER STM32F103 ===================== */
#define REG32(addr)     (*(volatile uint32_t *)(addr))

// RCC (Base: 0x40021000)
#define RCC_APB2ENR     REG32(0x40021018UL)
#define RCC_APB1ENR     REG32(0x4002101CUL)

// AFIO (Base: 0x40010000)
#define AFIO_EXTICR1    REG32(0x40010008UL)
#define AFIO_EXTICR2    REG32(0x4001000CUL)

// EXTI (Base: 0x40010400)
#define EXTI_IMR        REG32(0x40010400UL)
#define EXTI_RTSR       REG32(0x40010408UL)
#define EXTI_FTSR       REG32(0x4001040CUL)
#define EXTI_PR         REG32(0x40010414UL)

// GPIOA (Base: 0x40010800)
#define GPIOA_CRL       REG32(0x40010800UL)
#define GPIOA_ODR       REG32(0x4001080CUL)

// GPIOB (Base: 0x40010C00)
#define GPIOB_CRL       REG32(0x40010C00UL)
#define GPIOB_CRH       REG32(0x40010C04UL)
#define GPIOB_IDR       REG32(0x40010C08UL)
#define GPIOB_BSRR      REG32(0x40010C10UL)

// GPIOC (Base: 0x40011000) - LED onboard PC13
#define GPIOC_CRH       REG32(0x40011004UL)
#define GPIOC_ODR       REG32(0x4001100CUL)
#define GPIOC_BSRR      REG32(0x40011010UL)

// TIM2 (Base: 0x40000000)
#define TIM2_CR1        REG32(0x40000000UL)
#define TIM2_DIER       REG32(0x4000000CUL)
#define TIM2_SR         REG32(0x40000010UL)
#define TIM2_CNT        REG32(0x40000024UL)
#define TIM2_PSC        REG32(0x40000028UL)
#define TIM2_ARR        REG32(0x4000002CUL)

// NVIC Interrupt Set-Enable Register 0 (IRQ 0..31)
#define NVIC_ISER0      REG32(0xE000E100UL)

/* ===================== KONFIGURASI HARDWARE ===================== */
#define MAX_LEVEL       5
#define DEBOUNCE_MS     180

// Index 0: PB0 (Merah), 1: PB1 (Hijau), 2: PB10 (Biru), 3: PB11 (Kuning)
static const uint16_t LED_PINS[4] = { (1U << 0), (1U << 1), (1U << 10), (1U << 11) };

/* ===================== VARIABEL GLOBAL ===================== */
volatile uint32_t ms_ticks      = 0;
volatile int8_t   btn_pressed   = -1;
volatile uint32_t last_btn_time = 0;

static uint16_t i2c_scl_pin = (1U << 8); // PB8 = SCL
static uint16_t i2c_sda_pin = (1U << 9); // PB9 = SDA
static uint8_t  lcd_addr    = (0x27 << 1);
static uint8_t  lcd_ok      = 0;

typedef enum {
    STATE_IDLE,
    STATE_SHOW_SEQUENCE,
    STATE_PLAYER_INPUT,
    STATE_LEVEL_UP,
    STATE_GAME_OVER,
    STATE_WIN
} GameState_t;

GameState_t state = STATE_IDLE;
uint8_t sequence[MAX_LEVEL];
uint8_t current_level = 0;
uint8_t input_index   = 0;
uint8_t high_score    = 0;

/* ===================== FUNGSI DELAY ===================== */
static void sw_i2c_delay(void) {
    for (volatile uint32_t i = 0; i < 45; i++);
}

static void rough_delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        for (volatile uint32_t j = 0; j < 800; j++);
    }
}

void delay_ms(uint32_t ms) {
    uint32_t start = ms_ticks;
    while ((ms_ticks - start) < ms) {
        __asm volatile ("nop");
    }
}

/* ===================== INISIALISASI PERIFERAL ===================== */
void RCC_Init(void) {
    // APB2ENR: AFIO (0), IOPA (2), IOPB (3), IOPC (4)
    RCC_APB2ENR |= (1U << 0) | (1U << 2) | (1U << 3) | (1U << 4);
    // APB1ENR: TIM2 (0)
    RCC_APB1ENR |= (1U << 0);
}

void GPIO_Init(void) {
    // 1. LED Output Push-Pull 2 MHz: PB0, PB1 (CRL) & PB10, PB11 (CRH)
    GPIOB_CRL &= ~((0xFU << 0) | (0xFU << 4));
    GPIOB_CRL |=  ((0x2U << 0) | (0x2U << 4));

    GPIOB_CRH &= ~((0xFU << 8) | (0xFU << 12));
    GPIOB_CRH |=  ((0x2U << 8) | (0x2U << 12));

    GPIOB_BSRR = ((1U << 0) | (1U << 1) | (1U << 10) | (1U << 11)) << 16;

    // 2. LED Onboard Blue Pill (PC13, Active LOW)
    GPIOC_CRH &= ~(0xFU << 20);
    GPIOC_CRH |=  (0x2U << 20);
    GPIOC_BSRR =  (1U << 13);

    // 3. Tombol Input Pull-Up: PA0, PA1, PA3, PA6
    // (PA2, PA4, PA5, PA7 dibiarkan floating / kosong)
    GPIOA_CRL = 0x48448488U;
    GPIOA_ODR &= ~((1U << 2) | (1U << 4) | (1U << 5) | (1U << 7));
    GPIOA_ODR |=  (1U << 0) | (1U << 1) | (1U << 3) | (1U << 6);

    // 4. I2C Bit-Bang Open-Drain 2 MHz (0x6) pada PB8 & PB9 (5V-tolerant)
        GPIOB_CRH &= ~((0xFU << 0) | (0xFU << 4));
        GPIOB_CRH |=  ((0x6U << 0) | (0x6U << 4));
        GPIOB_BSRR =  (1U << 8) | (1U << 9);
}

void EXTI_Init(void) {
    AFIO_EXTICR1 &= ~(0xFFFFU);                                      // PA0, PA1, PA3 -> EXTI0, EXTI1, EXTI3
    AFIO_EXTICR2 &= ~(0xFU << 8);                                    // PA6 -> EXTI6
    EXTI_IMR      =  (1U << 0) | (1U << 1) | (1U << 3) | (1U << 6);
    EXTI_FTSR     =  (1U << 0) | (1U << 1) | (1U << 3) | (1U << 6);  // Falling edge
    EXTI_RTSR     =  0x00U;
    EXTI_PR       =  (1U << 0) | (1U << 1) | (1U << 3) | (1U << 6);  // Bersihkan flag pending
    NVIC_ISER0   |=  (1U << 6) | (1U << 7) | (1U << 9) | (1U << 23); // IRQ 23 = EXTI9_5
}

void TIM2_Init(void) {
    TIM2_PSC  = 7;      // 8 MHz / 8 = 1 MHz
    TIM2_ARR  = 999;    // 1 ms tick
    TIM2_DIER |= (1U << 0);
    TIM2_CR1  |= (1U << 0);
    NVIC_ISER0 |= (1U << 28);
}

/* ===================== DRIVER SOFTWARE I2C (REGISTER GPIO) ===================== */
static inline void SCL_H(void) { GPIOB_BSRR = i2c_scl_pin; }
static inline void SCL_L(void) { GPIOB_BSRR = ((uint32_t)i2c_scl_pin << 16); }
static inline void SDA_H(void) { GPIOB_BSRR = i2c_sda_pin; }
static inline void SDA_L(void) { GPIOB_BSRR = ((uint32_t)i2c_sda_pin << 16); }

static void SW_I2C_Recover(void) {
    SDA_H();
    SCL_H();
    sw_i2c_delay();
    for (uint8_t i = 0; i < 9; i++) {
        SCL_L(); sw_i2c_delay();
        SCL_H(); sw_i2c_delay();
    }
    SDA_L(); sw_i2c_delay();
    SCL_H(); sw_i2c_delay();
    SDA_H(); sw_i2c_delay();
}

static uint8_t SW_I2C_SendRawByte(uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        if (byte & 0x80) SDA_H();
        else             SDA_L();
        sw_i2c_delay();
        SCL_H();
        sw_i2c_delay();
        SCL_L();
        sw_i2c_delay();
        byte <<= 1;
    }

    // Baca ACK (LOW = ACK, HIGH = NACK)
    SDA_H();
    sw_i2c_delay();
    SCL_H();
    sw_i2c_delay();
    uint8_t ack = (GPIOB_IDR & i2c_sda_pin) ? 0 : 1;
    SCL_L();
    sw_i2c_delay();
    return ack;
}

static uint8_t SW_I2C_WriteByte(uint8_t addr, uint8_t data) {
    SDA_H();
    SCL_H();
    sw_i2c_delay();

    if (!(GPIOB_IDR & i2c_sda_pin) || !(GPIOB_IDR & i2c_scl_pin)) {
        return 0;
    }

    // START
    SDA_L(); sw_i2c_delay();
    SCL_L(); sw_i2c_delay();

    uint8_t ok = SW_I2C_SendRawByte(addr);
    if (ok) {
        ok = SW_I2C_SendRawByte(data);
    }

    // STOP
    SDA_L(); sw_i2c_delay();
    SCL_H(); sw_i2c_delay();
    SDA_H(); sw_i2c_delay();

    return ok;
}

/* ===================== DRIVER LCD 16x2 I2C (PCF8574) ===================== */
static uint8_t LCD_ScanWithCurrentPins(void) {
    static const uint8_t addrs[] = {
        0x27, 0x3F,
        0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
        0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E
    };

    SW_I2C_Recover();
    for (uint8_t i = 0; i < (uint8_t)sizeof(addrs); i++) {
        if (SW_I2C_WriteByte((uint8_t)(addrs[i] << 1), 0x08)) {
            lcd_addr = (uint8_t)(addrs[i] << 1);
            return 1;
        }
        delay_ms(2);
    }
    return 0;
}

static void LCD_Detect(void) {
    lcd_ok = 0;

    // 1. Urutan standar: PB8 = SCL, PB9 = SDA
    i2c_scl_pin = (1U << 8);
    i2c_sda_pin = (1U << 9);
    if (LCD_ScanWithCurrentPins()) {
        lcd_ok = 1;
        return;
    }

    // 2. Cadangan jika kabel SCL & SDA tertukar
    i2c_scl_pin = (1U << 9);
    i2c_sda_pin = (1U << 8);
    if (LCD_ScanWithCurrentPins()) {
        lcd_ok = 1;
        return;
    }

    i2c_scl_pin = (1U << 8);
    i2c_sda_pin = (1U << 9);
}

static void LCD_SendNibble(uint8_t nibble, uint8_t rs) {
    if (!lcd_ok) return;
    uint8_t data = (nibble & 0xF0) | 0x08 | (rs ? 0x01 : 0x00); // 0x08 = Backlight ON
    SW_I2C_WriteByte(lcd_addr, data);
    SW_I2C_WriteByte(lcd_addr, data | 0x04);   // EN = 1
    delay_ms(1);
    SW_I2C_WriteByte(lcd_addr, data & ~0x04);  // EN = 0
    delay_ms(1);
}

static void LCD_SendByte(uint8_t byte, uint8_t rs) {
    if (!lcd_ok) return;
    LCD_SendNibble(byte & 0xF0, rs);
    LCD_SendNibble((byte << 4) & 0xF0, rs);
}

void LCD_Cmd(uint8_t cmd)   { LCD_SendByte(cmd, 0); }
void LCD_Data(uint8_t data) { LCD_SendByte(data, 1); }

void LCD_Clear(void) {
    if (!lcd_ok) return;
    LCD_Cmd(0x01);
    delay_ms(3);
}

void LCD_SetCursor(uint8_t row, uint8_t col) {
    if (!lcd_ok) return;
    LCD_Cmd((row == 0 ? 0x80 : 0xC0) + col);
}

void LCD_Print(const char *str) {
    if (!lcd_ok) return;
    while (*str) {
        LCD_Data((uint8_t)*str++);
    }
}

void LCD_Init(void) {
    delay_ms(100);
    LCD_Detect();
    if (!lcd_ok) return;

    LCD_SendNibble(0x30, 0); delay_ms(5);
    LCD_SendNibble(0x30, 0); delay_ms(2);
    LCD_SendNibble(0x30, 0); delay_ms(2);
    LCD_SendNibble(0x20, 0); delay_ms(5);

    LCD_Cmd(0x28);  // 4-bit, 2 baris, 5x8
    LCD_Cmd(0x08);  // Display OFF
    LCD_Clear();
    LCD_Cmd(0x06);  // Entry mode
    LCD_Cmd(0x0C);  // Display ON, kursor OFF
}

/* ===================== KONTROL LED ===================== */
void LED_Set(uint8_t idx, uint8_t on) {
    if (idx > 3) return;
    if (on) GPIOB_BSRR = LED_PINS[idx];
    else    GPIOB_BSRR = (uint32_t)LED_PINS[idx] << 16;
}

void LED_All(uint8_t on) {
    for (uint8_t i = 0; i < 4; i++) LED_Set(i, on);
}

void LED_Flash(uint8_t idx, uint32_t duration_ms) {
    LED_Set(idx, 1);
    delay_ms(duration_ms);
    LED_Set(idx, 0);
}

/* ===================== INTERRUPT SERVICE ROUTINES ===================== */
void TIM2_IRQHandler(void) {
    if (TIM2_SR & (1U << 0)) {
        TIM2_SR &= ~(1U << 0);
        ms_ticks++;
    }
}

static void Handle_Button_IRQ(uint8_t btn_id, uint32_t exti_bit) {
    if (EXTI_PR & exti_bit) {
        EXTI_PR = exti_bit;
        if ((ms_ticks - last_btn_time) > DEBOUNCE_MS) {
            btn_pressed   = btn_id;
            last_btn_time = ms_ticks;
        }
    }
}

void EXTI0_IRQHandler(void)   { Handle_Button_IRQ(0, (1U << 0)); } // PA0 -> LED 0 (PB0)
void EXTI1_IRQHandler(void)   { Handle_Button_IRQ(1, (1U << 1)); } // PA1 -> LED 1 (PB1)
void EXTI3_IRQHandler(void)   { Handle_Button_IRQ(3, (1U << 3)); } // PA3 -> LED 3 (PB11)
void EXTI9_5_IRQHandler(void) { Handle_Button_IRQ(2, (1U << 6)); } // PA6 -> LED 2 (PB10)

/* ===================== MAIN LOOP (STATE MACHINE) ===================== */
int main(void) {
    char buf[17];
    uint32_t hb = 0;

    RCC_Init();
    GPIO_Init();

    // Tes nyala awal berurutan: PB0 -> PB1 -> PB10 -> PB11
    for (uint8_t i = 0; i < 4; i++) {
        LED_Set(i, 1);
        GPIOC_BSRR = (1U << (13 + 16)); // PC13 ON
        rough_delay_ms(350);
        LED_Set(i, 0);
        GPIOC_BSRR = (1U << 13);        // PC13 OFF
        rough_delay_ms(120);
    }

    TIM2_Init();
    EXTI_Init();
    LCD_Init();

    while (1) {
        switch (state) {
            case STATE_IDLE:
                LCD_Clear();
                LCD_SetCursor(0, 2); LCD_Print("SIMON SAYS");
                LCD_SetCursor(1, 0); LCD_Print("Ayo Tekan Tombol");

                btn_pressed = -1;
                hb = ms_ticks;
                while (btn_pressed == -1) {
                    // Lambat (500ms) = LCD OK; Cepat (100ms) = tidak ada ACK di PB6/PB7
                    uint32_t interval = lcd_ok ? 500 : 100;
                    if ((ms_ticks - hb) >= interval) {
                        hb = ms_ticks;
                        GPIOC_ODR ^= (1U << 13);
                    }
                }

                GPIOC_BSRR = (1U << 13);
                srand(ms_ticks ^ TIM2_CNT);
                btn_pressed   = -1;
                current_level = 0;
                delay_ms(300);
                state = STATE_SHOW_SEQUENCE;
                break;

            case STATE_SHOW_SEQUENCE:
                if (current_level < MAX_LEVEL) {
                    sequence[current_level] = rand() % 4;
                    current_level++;
                }

                LCD_Clear();
                snprintf(buf, sizeof(buf), "Level: %d/%d", current_level, MAX_LEVEL);
                LCD_SetCursor(0, 0); LCD_Print(buf);
                LCD_SetCursor(1, 0); LCD_Print("PERHATIKAN LED  ");
                delay_ms(500);

                for (uint8_t i = 0; i < current_level; i++) {
                    LED_Flash(sequence[i], 450);
                    delay_ms(200);
                }

                btn_pressed = -1;
                input_index = 0;
                LCD_SetCursor(1, 0); LCD_Print("GILIRAN ANDA!   ");
                state = STATE_PLAYER_INPUT;
                break;

            case STATE_PLAYER_INPUT:
                if (btn_pressed != -1) {
                    int8_t pressed = btn_pressed;
                    btn_pressed = -1;

                    LED_Flash((uint8_t)pressed, 250);

                    if ((uint8_t)pressed == sequence[input_index]) {
                        input_index++;
                        if (input_index >= current_level) {
                            state = STATE_LEVEL_UP;
                        }
                    } else {
                        state = STATE_GAME_OVER;
                    }
                }
                break;

            case STATE_LEVEL_UP:
                if (current_level > high_score) high_score = current_level;
                if (current_level >= MAX_LEVEL) {
                    state = STATE_WIN;
                } else {
                    LCD_SetCursor(1, 0); LCD_Print("Benar!       ");
                    delay_ms(700);
                    state = STATE_SHOW_SEQUENCE;
                }
                break;

            case STATE_GAME_OVER:
                LCD_Clear();
                LCD_SetCursor(0, 3); LCD_Print("ANDA KALAH :(");
                snprintf(buf, sizeof(buf), "Score:%d Hi:%d", (current_level > 0 ? current_level - 1 : 0), high_score);
                LCD_SetCursor(1, 0); LCD_Print(buf);

                for (uint8_t i = 0; i < 3; i++) {
                    LED_All(1); delay_ms(200);
                    LED_All(0); delay_ms(200);
                }

                btn_pressed = -1;
                while (btn_pressed == -1);
                btn_pressed = -1;
                delay_ms(300);
                state = STATE_IDLE;
                break;

            case STATE_WIN:
                LCD_Clear();
                LCD_SetCursor(0, 4); LCD_Print("ANDA MENANG!");
                snprintf(buf, sizeof(buf), "Score:%d Hi:%d", current_level, high_score);
                LCD_SetCursor(1, 0); LCD_Print(buf);

                for (uint8_t r = 0; r < 2; r++) {
                    for (uint8_t i = 0; i < 4; i++) {
                        LED_Flash(i, 120);
                    }
                }
                LED_All(1); delay_ms(400);
                LED_All(0);

                btn_pressed = -1;
                while (btn_pressed == -1);
                btn_pressed = -1;
                delay_ms(300);
                state = STATE_IDLE;
                break;
        }
    }
}

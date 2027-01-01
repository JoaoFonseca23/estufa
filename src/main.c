#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ==================== CONFIGURAÇÕES / CALIBRAÇÃO ==================== */
#define LCD_ADDR      0x27   // Se o LCD continuar só com quadrados, testar 0x3F
#define SOIL_DRY      980    // Valor ADC do YL-38 com a sonda seca no ar
#define SOIL_WET      320    // Valor ADC do YL-38 mergulhada em água
#define WATER_THRESH  300    // Ajustar com o sensor único (ADC1)

/* ==================== MAPEAMENTO DE PINOS (Estufa.pdf) ==================== */
// Port D
#define DHT_MASK       0b00000100 // PD2, pino 4
#define LED_1HZ_MASK   0b00001000 // PD3, pino 5 (LED vermelho de estado 1 Hz)
#define PUMP_MASK      0b00010000 // PD4, pino 6 (MOSFET Bomba)
#define BTN_MENU_MASK  0b00100000 // PD5, pino 11 (SW1: Alterna parâmetro a editar)
#define BTN_UP_MASK    0b01000000 // PD6, pino 12 (SW2: Aumenta valor)
#define BTN_DOWN_MASK  0b10000000 // PD7, pino 13 (SW3: Diminui valor)

// Port B
#define PTC_MASK      0b00000001 // PB0, pino 14 (MOSFET Aquecedores PTC)
#define FAN_PWM_MASK  0b00000010 // PB1, pino 15 (MOSFET Ventoinhas - OC1A Timer1 PWM)

// Port C
#define WATER_LED_MASK 0b00000100 // PC2, pino 25 (LED de água)

/* ==================== VARIÁVEIS GLOBAIS ==================== */
static volatile uint32_t ms_ticks = 0;

// Buffer de receção UART (Bluetooth JDY-23)
#define RX_BUF_SIZE 32
static volatile char rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_idx = 0;
static volatile uint8_t rx_ready = 0;

// Leituras dos sensores
static uint8_t temp_c = 22;
static uint8_t hum_ar = 55;
static uint8_t dht_ok = 0;
static uint8_t solo_pct = 50;
static uint8_t agua_presente = 0; // 0=sem água, 1=água detetada

// Alvos (Setpoints) ajustáveis via Botões ou Bluetooth
static uint8_t alvo_temp = 20;     // °C (15..40)
static uint8_t alvo_solo = 40;     // % mínimo (10..90)
static uint8_t alvo_hum_max = 80;  // % máximo (40..95)

// Estado dos atuadores
static uint8_t fan_pct = 0;
static volatile uint8_t pump_on = 0;
static uint8_t pump_manual = 0; // 0=controlo automático, 1=controlo manual BLE
static uint8_t ptc_on = 0;
static const char *warn_str = "OK";

// Menu local dos botões (0=Normal, 1=Temp, 2=Solo, 3=HumMax)
static uint8_t edit_mode = 0;

/* ==================== TIMER0 (1 ms) E LED 1 Hz ==================== */
ISR(TIMER0_COMPA_vect) {
    ms_ticks++;
    if ((ms_ticks % 500) == 0) {
        PORTD ^= LED_1HZ_MASK;
    }

    // PWM de software a 50% na PD4: 1 ms ligada, 1 ms desligada (500 Hz)
    if (pump_on && (ms_ticks & 1)) PORTD |= PUMP_MASK;
    else                           PORTD &= 0b11101111;
}

static void timer0_init(void) {
    TCCR0A = 0b00000010; // WGM01: modo CTC
    TCCR0B = 0b00000011; // CS01 e CS00: prescaler 64
    OCR0A = 249;                        // 16MHz / 64 / 250 = 1000 Hz (1 ms)
    TIMSK0 = 0b00000010; // OCIE0A: interrupção por comparação
}

static uint32_t millis(void) {
    uint32_t t;
    cli();
    t = ms_ticks;
    sei();
    return t;
}

/* ==================== TIMER1 (PWM VENTOINHAS EM PB1) ==================== */
static void pwm_init(void) {
    DDRB |= FAN_PWM_MASK;
    PORTB &= 0b11111101; // PB1=0: garante 0 V reais no arranque
    // Fast PWM 8-bit, prescaler 64 (~976 Hz). COM1A1 fica desligado a 0%
    TCCR1A = 0b00000001; // WGM10
    TCCR1B = 0b00001011; // WGM12, CS11 e CS10
    OCR1A = 0;
}

static void set_fan_percent(uint8_t pct) {
    if (pct > 100) pct = 100;
    fan_pct = pct;

    if (pct == 0) {
        // Desliga o pino do comparador OC1A para eliminar o pulso residual de 1/256
        TCCR1A &= 0b01111111; // COM1A1=0
        PORTB &= 0b11111101;  // PB1=0
        OCR1A = 0;
    } else {
        OCR1A = (uint8_t)(((uint16_t)pct * 255) / 100);
        TCCR1A |= 0b10000000; // COM1A1=1
    }
}

/* ==================== UART 9600 BPS (BLUETOOTH JDY-23) ==================== */
ISR(USART_RX_vect) {
    char c = UDR0;
    if (rx_ready) return; // Evita sobrescrever comando ainda não processado

    if (c == '\n' || c == '\r') {
        if (rx_idx > 0) {
            rx_buf[rx_idx] = '\0';
            rx_ready = 1;
            rx_idx = 0;
        }
    } else if (rx_idx < (RX_BUF_SIZE - 1)) {
        rx_buf[rx_idx++] = c;
    }
}

static void uart_init(void) {
    uint16_t ubrr = 103; // 9600 bps @ 16 MHz (erro +0,16%)
    UCSR0A = 0;          // Garante U2X0 = 0
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)ubrr;
    UCSR0B = 0b10011000; // RXCIE0, RXEN0 e TXEN0
    UCSR0C = 0b00000110; // UCSZ01 e UCSZ00: 8N1
}

static void uart_putc(char c) {
    while (!(UCSR0A & 0b00100000)); // UDRE0
    UDR0 = c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc(*s++);
}

/* ==================== I2C (TWI) COM TIMEOUT + LCD 16x2 ==================== */
static void i2c_init(void) {
    // Ativa pull-ups internos em SDA (PC4) e SCL (PC5) como salvaguarda
    PORTC |= 0b00110000; // PC4 (SDA) e PC5 (SCL)
    TWSR = 0x00;
    TWBR = 72; // ~100 kHz @ 16 MHz
    TWCR = 0b00000100; // TWEN
}

static uint8_t i2c_wait(void) {
    uint16_t timeout = 2000; // ~1 ms @ 16 MHz (suficiente para 1 byte a 100 kHz)
    while (!(TWCR & 0b10000000)) { // TWINT
        if (--timeout == 0) {
            // Reinicia o periférico TWI em caso de barramento preso
            TWCR = 0;
            TWCR = 0b00000100; // TWEN
            return 0;
        }
    }
    return 1;
}

static uint8_t i2c_start(uint8_t addr) {
    TWCR = 0b10100100; // TWINT, TWSTA e TWEN
    if (!i2c_wait()) return 0;

    TWDR = addr;
    TWCR = 0b10000100; // TWINT e TWEN
    if (!i2c_wait()) return 0;

    // Verifica se o escravo respondeu com ACK (SLA+W ACK = 0x18)
    if ((TWSR & 0b11111000) != 0b00011000) {
        TWCR = 0b10010100; // TWINT, TWSTO e TWEN
        return 0;
    }
    return 1;
}

static uint8_t i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = 0b10000100; // TWINT e TWEN
    return i2c_wait();
}

static void i2c_stop(void) {
    TWCR = 0b10010100; // TWINT, TWSTO e TWEN
    uint16_t timeout = 1000;
    while ((TWCR & 0b00010000) && (--timeout > 0)); // TWSTO
}

static void lcd_write_nibble(uint8_t nibble, uint8_t rs) {
    uint8_t data = (nibble & 0b11110000) | 0b00001000 | (rs ? 0b00000001 : 0b00000000); // Backlight ON
    if (!i2c_start(LCD_ADDR << 1)) return; // Sai logo se o LCD não responder
    i2c_write(data);        // Estabiliza RS e dados com EN = 0
    i2c_write(data | 0b00000100); // Pulso EN = 1
    i2c_write(data);        // EN = 0 (latch)
    i2c_stop();
    _delay_us(50);
}

static void lcd_cmd(uint8_t cmd) {
    lcd_write_nibble(cmd & 0b11110000, 0);
    lcd_write_nibble((cmd << 4) & 0b11110000, 0);
    if (cmd <= 0x02) _delay_ms(2);
}

static void lcd_data(uint8_t data) {
    lcd_write_nibble(data & 0b11110000, 1);
    lcd_write_nibble((data << 4) & 0b11110000, 1);
}

static void lcd_init(void) {
    _delay_ms(50);
    lcd_write_nibble(0x30, 0); _delay_ms(5);
    lcd_write_nibble(0x30, 0); _delay_us(150);
    lcd_write_nibble(0x30, 0); _delay_us(150);
    lcd_write_nibble(0x20, 0); _delay_us(150); // Modo 4-bit
    lcd_cmd(0x28);                             // 2 linhas, 5x8
    lcd_cmd(0x0C);                             // Display ON, cursor OFF
    lcd_cmd(0x06);                             // Incremento automático
    lcd_cmd(0x01);                             // Limpar ecrã
}

static void lcd_set_cursor(uint8_t row, uint8_t col) {
    lcd_cmd((row == 0 ? 0x80 : 0xC0) + col);
}

static void lcd_print(const char *s) {
    while (*s) lcd_data(*s++);
}

/* ==================== ADC (YL-38 E 3x KS0048) ==================== */
static void adc_init(void) {
    ADMUX = 0b01000000; // REFS0: referência AVCC (5V)
    ADCSRA = 0b10000111; // ADEN e ADPS2:0: prescaler 128
}

static uint16_t adc_read(uint8_t ch) {
    ADMUX = (ADMUX & 0b11110000) | (ch & 0b00000111);
    // 1.ª conversão descartada para estabilizar o condensador S&H após troca de canal
    ADCSRA |= 0b01000000; // ADSC
    while (ADCSRA & 0b01000000);
    // 2.ª conversão válida
    ADCSRA |= 0b01000000; // ADSC
    while (ADCSRA & 0b01000000);
    return ADC;
}

/* ==================== SENSOR DHT11 (PD2) ==================== */
static uint8_t dht11_read(uint8_t *t_out, uint8_t *h_out) {
    uint8_t data[5] = {0};
    uint16_t timeout;

    // Pulso de início: LOW durante 20 ms
    DDRD |= DHT_MASK;
    PORTD &= 0b11111011;
    _delay_ms(20);

    // Liberta a linha para entrada com pull-up sem forçar HIGH como saída
    DDRD &= 0b11111011;
    PORTD |= DHT_MASK;
    _delay_us(30);

    cli(); // Protege temporizações de microssegundos

    // Resposta do DHT11: espera LOW (~80us) -> HIGH (~80us) -> LOW
    timeout = 200;
    while (PIND & DHT_MASK)          { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
    timeout = 200;
    while (!(PIND & DHT_MASK))       { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
    timeout = 200;
    while (PIND & DHT_MASK)          { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }

    // Leitura dos 40 bits
    for (uint8_t i = 0; i < 40; i++) {
        timeout = 200;
        while (!(PIND & DHT_MASK))       { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
        _delay_us(35);
        if (PIND & DHT_MASK) {
            data[i / 8] |= (0b10000000 >> (i % 8));
            timeout = 200;
            while (PIND & DHT_MASK)       { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
        }
    }
    sei();

    if ((data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0) ||
        ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4])) {
        return 0;
    }

    *h_out = data[0];
    *t_out = data[2];
    return 1;
}

/* ==================== LEITURA DE SENSORES ==================== */
static void ler_sensores(void) {
    uint8_t t, h;
    if (dht11_read(&t, &h)) {
        temp_c = t;
        hum_ar = h;
        dht_ok = 1;
    } else {
        dht_ok = 0;
    }

    // Humidade do solo (PC0 / ADC0)
    int16_t raw = (int16_t)adc_read(0);
    if (raw >= SOIL_DRY) solo_pct = 0;
    else if (raw <= SOIL_WET) solo_pct = 100;
    else solo_pct = (uint8_t)(((int32_t)(SOIL_DRY - raw) * 100) / (SOIL_DRY - SOIL_WET));

    // Sensor único de água (PC1 / ADC1)
    uint16_t agua_adc = adc_read(1);
    agua_presente = (agua_adc > WATER_THRESH);
    if (agua_presente) PORTC |= WATER_LED_MASK;
    else               PORTC &= 0b11111011;
}

/* ==================== LÓGICA DE CONTROLO ==================== */
static void atualizar_controlo(void) {
    warn_str = "OK";

    // 1. Controlo de Temperatura sem zona morta
    // Abaixo do alvo aquece; acima do alvo ventila; no alvo, ambos desligados.
    if (temp_c < alvo_temp) {
        ptc_on = 1;
        set_fan_percent(0);
    } else if (temp_c > alvo_temp) {
        ptc_on = 0;
        set_fan_percent(100);
    } else {
        ptc_on = 0;
        set_fan_percent(0);
    }

    // 2. Controlo / Alerta de Humidade do Ar
    if (dht_ok && hum_ar > alvo_hum_max) {
        ptc_on = 0;
        if (fan_pct < 100) set_fan_percent(100); // Extrai excesso de humidade
    } else if (dht_ok && hum_ar < 40) {
        warn_str = "AR_SECO";
    }

    // 3. Controlo de Rega com Proteção de Depósito Vazio
    if (!agua_presente) {
        pump_on = 0;
        warn_str = "SEM_AGUA";
    } else if (!pump_manual) {
        if (solo_pct < alvo_solo)           pump_on = 1;
        else if (solo_pct >= alvo_solo + 5) pump_on = 0; // Histerese de 5%
    }

    if (!dht_ok && strcmp(warn_str, "OK") == 0) {
        warn_str = "ERRO_DHT";
    }

    // Aplicar saídas físicas aos MOSFETs
    if (ptc_on) PORTB |= PTC_MASK; else PORTB &= 0b11111110;
    if (!pump_on) PORTD &= 0b11101111;
}

/* ==================== COMANDOS BLUETOOTH (T=, S=, H=, P=) ==================== */
static void processar_bluetooth(void) {
    if (!rx_ready) return;

    char cmd[RX_BUF_SIZE];
    cli();
    strncpy(cmd, (const char *)rx_buf, RX_BUF_SIZE);
    cmd[RX_BUF_SIZE - 1] = '\0';
    rx_ready = 0;
    sei();

    if (cmd[1] == '=') {
        int val = atoi(&cmd[2]);
        char key = cmd[0];
        if ((key == 'T' || key == 't') && val >= 15 && val <= 40)      alvo_temp = (uint8_t)val;
        else if ((key == 'S' || key == 's') && val >= 10 && val <= 90) alvo_solo = (uint8_t)val;
        else if ((key == 'H' || key == 'h') && val >= 40 && val <= 95) alvo_hum_max = (uint8_t)val;
        else if (key == 'P' || key == 'p') {
            if (cmd[2] == 'A' || cmd[2] == 'a') {
                pump_manual = 0; // Retoma a rega automática por humidade do solo
            } else if (val == 0 || val == 1) {
                pump_manual = 1;
                pump_on = (val == 1 && agua_presente); // Nunca liga sem água
            }
        }
    }
}

/* ==================== TELEMETRIA PARA A DASHBOARD ==================== */
static void enviar_telemetria(void) {
    char msg[96];
    snprintf(msg, sizeof(msg),
        "T:%u,H:%u,S:%u,W:%u,AT:%u,AS:%u,AH:%u,FAN:%u,PUMP:%u,PM:%u,PTC:%u,WARN:%s\n",
        temp_c, hum_ar, solo_pct, agua_presente,
        alvo_temp, alvo_solo, alvo_hum_max,
        fan_pct, pump_on, pump_manual, ptc_on, warn_str);
    uart_puts(msg);
}

/* ==================== BOTÕES LOCAIS (SW1, SW2, SW3) ==================== */
static void ler_botoes(void) {
    static uint32_t last_btn = 0;
    if ((millis() - last_btn) < 220) return;

    if (!(PIND & BTN_MENU_MASK)) {
        edit_mode = (edit_mode + 1) % 4;
        last_btn = millis();
    } else if (!(PIND & BTN_UP_MASK)) {
        if (edit_mode == 1 && alvo_temp < 40)          alvo_temp++;
        else if (edit_mode == 2 && alvo_solo <= 85)    alvo_solo += 5;
        else if (edit_mode == 3 && alvo_hum_max <= 90) alvo_hum_max += 5;
        last_btn = millis();
    } else if (!(PIND & BTN_DOWN_MASK)) {
        if (edit_mode == 1 && alvo_temp > 15)          alvo_temp--;
        else if (edit_mode == 2 && alvo_solo >= 15)    alvo_solo -= 5;
        else if (edit_mode == 3 && alvo_hum_max >= 45) alvo_hum_max -= 5;
        last_btn = millis();
    }
}

/* ==================== ATUALIZAÇÃO DO LCD 16x2 ==================== */
static void atualizar_lcd(void) {
    char l1[17], l2[17];
    // Formato exato de 16 caracteres (suporta 0..100% no solo sem cortar dígitos)
    snprintf(l1, sizeof(l1), "T:%2uC H:%2u%% S%3u", temp_c, hum_ar, solo_pct);

    if (edit_mode == 1) {
        snprintf(l2, sizeof(l2), ">Alvo Temp: %2uC ", alvo_temp);
    } else if (edit_mode == 2) {
        snprintf(l2, sizeof(l2), ">Solo Min:  %2u%% ", alvo_solo);
    } else if (edit_mode == 3) {
        snprintf(l2, sizeof(l2), ">Ar Max:    %2u%% ", alvo_hum_max);
    } else if (!agua_presente) {
        snprintf(l2, sizeof(l2), "!! SEM AGUA !!  ");
    } else if (strcmp(warn_str, "AR_SECO") == 0) {
        snprintf(l2, sizeof(l2), "AVISO: AR SECO  ");
    } else {
        snprintf(l2, sizeof(l2), "A:%2uC S:%2u%% W:OK", alvo_temp, alvo_solo);
    }

    lcd_set_cursor(0, 0); lcd_print(l1);
    lcd_set_cursor(1, 0); lcd_print(l2);
}

/* ==================== FUNÇÃO PRINCIPAL ==================== */
int main(void) {
    // Saídas: LED 1 Hz (PD3), Bomba (PD4) e Aquecedores PTC (PB0)
    DDRD |= LED_1HZ_MASK | PUMP_MASK;
    DDRB |= PTC_MASK;
    DDRC |= WATER_LED_MASK;
    PORTC &= 0b11111011; // LED de água começa apagado

    // Entradas: Botões com pull-up interno ativado (PD5, PD6, PD7)
    DDRD &= 0b00011111; // PD5, PD6 e PD7 como entradas
    PORTD |= BTN_MENU_MASK | BTN_UP_MASK | BTN_DOWN_MASK; // Pull-ups

    timer0_init();
    pwm_init();
    uart_init();
    i2c_init();
    adc_init();

    // Ativa interrupções ANTES do LCD: garante LED 1 Hz e Bluetooth mesmo se o LCD falhar
    sei();

    lcd_init();
    lcd_set_cursor(0, 0); lcd_print("Estufa LABSI v1 ");
    lcd_set_cursor(1, 0); lcd_print("A iniciar...    ");
    _delay_ms(1200);

    // Envia logo uma primeira leitura ao arrancar
    ler_sensores();
    atualizar_controlo();
    enviar_telemetria();
    atualizar_lcd();

    uint32_t t_sensors = millis();
    uint32_t t_lcd = millis();

    while (1) {
        processar_bluetooth();
        ler_botoes();

        // A cada 2 segundos: lê sensores, atualiza atuadores e envia Bluetooth
        if ((millis() - t_sensors) >= 2000) {
            t_sensors = millis();
            ler_sensores();
            atualizar_controlo();
            enviar_telemetria();
        }

        // A cada 250 ms: atualiza o LCD (resposta rápida aos botões)
        if ((millis() - t_lcd) >= 250) {
            t_lcd = millis();
            atualizar_lcd();
        }
    }
}

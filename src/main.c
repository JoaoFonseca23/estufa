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
#define WATER_THRESH  300    // Limiar ADC dos KS0048 (acima = tem água)

/* ==================== MAPEAMENTO DE PINOS (Estufa.pdf) ==================== */
// Port D
#define DHT_PIN       PD2    // Pino 4
#define LED_1HZ_PIN   PD3    // Pino 5  (LED vermelho de estado 1 Hz)
#define PUMP_PIN      PD4    // Pino 6  (MOSFET Bomba)
#define BTN_MENU_PIN  PD5    // Pino 11 (SW1: Alterna parâmetro a editar)
#define BTN_UP_PIN    PD6    // Pino 12 (SW2: Aumenta valor)
#define BTN_DOWN_PIN  PD7    // Pino 13 (SW3: Diminui valor)

// Port B
#define PTC_PIN       PB0    // Pino 14 (MOSFET Aquecedores PTC)
#define FAN_PWM_PIN   PB1    // Pino 15 (MOSFET Ventoinhas - OC1A Timer1 PWM)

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
static uint8_t agua_nivel = 0; // 0=VAZIO, 1=BAIXO, 2=MEDIO, 3=ALTO

// Alvos (Setpoints) ajustáveis via Botões ou Bluetooth
static uint8_t alvo_temp = 20;     // °C (15..40)
static uint8_t alvo_solo = 40;     // % mínimo (10..90)
static uint8_t alvo_hum_max = 80;  // % máximo (40..95)

// Estado dos atuadores
static uint8_t fan_pct = 0;
static uint8_t pump_on = 0;
static uint8_t ptc_on = 0;
static const char *warn_str = "OK";

// Menu local dos botões (0=Normal, 1=Temp, 2=Solo, 3=HumMax)
static uint8_t edit_mode = 0;

/* ==================== TIMER0 (1 ms) E LED 1 Hz ==================== */
ISR(TIMER0_COMPA_vect) {
    ms_ticks++;
    if ((ms_ticks % 500) == 0) {
        PORTD ^= (1 << LED_1HZ_PIN);
    }
}

static void timer0_init(void) {
    TCCR0A = (1 << WGM01);              // Modo CTC
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler 64
    OCR0A = 249;                        // 16MHz / 64 / 250 = 1000 Hz (1 ms)
    TIMSK0 = (1 << OCIE0A);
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
    DDRB |= (1 << FAN_PWM_PIN);
    PORTB &= ~(1 << FAN_PWM_PIN); // Garante 0 V reais no arranque
    // Fast PWM 8-bit, prescaler 64 (~976 Hz). COM1A1 fica desligado a 0%
    TCCR1A = (1 << WGM10);
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
    OCR1A = 0;
}

static void set_fan_percent(uint8_t pct) {
    if (pct > 100) pct = 100;
    fan_pct = pct;

    if (pct == 0) {
        // Desliga o pino do comparador OC1A para eliminar o pulso residual de 1/256
        TCCR1A &= ~(1 << COM1A1);
        PORTB &= ~(1 << FAN_PWM_PIN);
        OCR1A = 0;
    } else {
        OCR1A = (uint8_t)(((uint16_t)pct * 255) / 100);
        TCCR1A |= (1 << COM1A1);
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
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
}

static void uart_putc(char c) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc(*s++);
}

/* ==================== I2C (TWI) COM TIMEOUT + LCD 16x2 ==================== */
static void i2c_init(void) {
    // Ativa pull-ups internos em SDA (PC4) e SCL (PC5) como salvaguarda
    PORTC |= (1 << PC4) | (1 << PC5);
    TWSR = 0x00;
    TWBR = 72; // ~100 kHz @ 16 MHz
    TWCR = (1 << TWEN);
}

static uint8_t i2c_wait(void) {
    uint16_t timeout = 2000; // ~1 ms @ 16 MHz (suficiente para 1 byte a 100 kHz)
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) {
            // Reinicia o periférico TWI em caso de barramento preso
            TWCR = 0;
            TWCR = (1 << TWEN);
            return 0;
        }
    }
    return 1;
}

static uint8_t i2c_start(uint8_t addr) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!i2c_wait()) return 0;

    TWDR = addr;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!i2c_wait()) return 0;

    // Verifica se o escravo respondeu com ACK (SLA+W ACK = 0x18)
    if ((TWSR & 0xF8) != 0x18) {
        TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
        return 0;
    }
    return 1;
}

static uint8_t i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    return i2c_wait();
}

static void i2c_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t timeout = 1000;
    while ((TWCR & (1 << TWSTO)) && (--timeout > 0));
}

static void lcd_write_nibble(uint8_t nibble, uint8_t rs) {
    uint8_t data = (nibble & 0xF0) | 0x08 | (rs ? 0x01 : 0x00); // 0x08 = Backlight ON
    if (!i2c_start(LCD_ADDR << 1)) return; // Sai logo se o LCD não responder
    i2c_write(data);        // Estabiliza RS e dados com EN = 0
    i2c_write(data | 0x04); // Pulso EN = 1
    i2c_write(data);        // EN = 0 (latch)
    i2c_stop();
    _delay_us(50);
}

static void lcd_cmd(uint8_t cmd) {
    lcd_write_nibble(cmd & 0xF0, 0);
    lcd_write_nibble((cmd << 4) & 0xF0, 0);
    if (cmd <= 0x02) _delay_ms(2);
}

static void lcd_data(uint8_t data) {
    lcd_write_nibble(data & 0xF0, 1);
    lcd_write_nibble((data << 4) & 0xF0, 1);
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
    ADMUX = (1 << REFS0); // Referência AVCC (5V)
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // Prescaler 128
}

static uint16_t adc_read(uint8_t ch) {
    ADMUX = (ADMUX & 0xF0) | (ch & 0x07);
    // 1.ª conversão descartada para estabilizar o condensador S&H após troca de canal
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    // 2.ª conversão válida
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

/* ==================== SENSOR DHT11 (PD2) ==================== */
static uint8_t dht11_read(uint8_t *t_out, uint8_t *h_out) {
    uint8_t data[5] = {0};
    uint16_t timeout;

    // Pulso de início: LOW durante 20 ms
    DDRD |= (1 << DHT_PIN);
    PORTD &= ~(1 << DHT_PIN);
    _delay_ms(20);

    // Liberta a linha para entrada com pull-up sem forçar HIGH como saída
    DDRD &= ~(1 << DHT_PIN);
    PORTD |= (1 << DHT_PIN);
    _delay_us(30);

    cli(); // Protege temporizações de microssegundos

    // Resposta do DHT11: espera LOW (~80us) -> HIGH (~80us) -> LOW
    timeout = 200;
    while (PIND & (1 << DHT_PIN))    { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
    timeout = 200;
    while (!(PIND & (1 << DHT_PIN))) { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
    timeout = 200;
    while (PIND & (1 << DHT_PIN))    { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }

    // Leitura dos 40 bits
    for (uint8_t i = 0; i < 40; i++) {
        timeout = 200;
        while (!(PIND & (1 << DHT_PIN))) { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
        _delay_us(35);
        if (PIND & (1 << DHT_PIN)) {
            data[i / 8] |= (1 << (7 - (i % 8)));
            timeout = 200;
            while (PIND & (1 << DHT_PIN)) { if (--timeout == 0) { sei(); return 0; } _delay_us(1); }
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

    // Nível de água (PC1=Baixo, PC2=Médio, PC3=Alto)
    uint8_t b = (adc_read(1) > WATER_THRESH);
    uint8_t m = (adc_read(2) > WATER_THRESH);
    uint8_t a = (adc_read(3) > WATER_THRESH);

    if (a && m && b) agua_nivel = 3;
    else if (m && b) agua_nivel = 2;
    else if (b)      agua_nivel = 1;
    else             agua_nivel = 0;
}

/* ==================== LÓGICA DE CONTROLO ==================== */
static void atualizar_controlo(void) {
    warn_str = "OK";

    // 1. Controlo de Temperatura com histerese de 1 °C
    // Abaixo do alvo, liga o aquecimento; mantém-no até alvo + 1 °C.
    if (ptc_on) {
        if (temp_c >= (alvo_temp + 1)) ptc_on = 0;
    } else if (temp_c < alvo_temp) {
        ptc_on = 1;
    }

    if (ptc_on) {
        set_fan_percent(0);
    } else if (temp_c > (alvo_temp + 1)) {
        uint8_t diff = temp_c - alvo_temp;
        if (diff >= 4)      set_fan_percent(100);
        else if (diff == 3) set_fan_percent(75);
        else                set_fan_percent(50);
    } else {
        set_fan_percent(0);
    }

    // 2. Controlo / Alerta de Humidade do Ar
    if (dht_ok && hum_ar > alvo_hum_max) {
        ptc_on = 0;
        if (fan_pct < 60) set_fan_percent(60); // Extrai excesso de humidade
    } else if (dht_ok && hum_ar < 40) {
        warn_str = "AR_SECO";
    }

    // 3. Controlo de Rega com Proteção de Depósito Vazio
    if (agua_nivel == 0) {
        pump_on = 0;
        warn_str = "SEM_AGUA";
    } else {
        if (solo_pct < alvo_solo)           pump_on = 1;
        else if (solo_pct >= alvo_solo + 5) pump_on = 0; // Histerese de 5%
    }

    if (!dht_ok && strcmp(warn_str, "OK") == 0) {
        warn_str = "ERRO_DHT";
    }

    // Aplicar saídas físicas aos MOSFETs
    if (ptc_on)  PORTB |= (1 << PTC_PIN);  else PORTB &= ~(1 << PTC_PIN);
    if (pump_on) PORTD |= (1 << PUMP_PIN); else PORTD &= ~(1 << PUMP_PIN);
}

/* ==================== COMANDOS BLUETOOTH (T=, S=, H=) ==================== */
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
    }
}

/* ==================== TELEMETRIA PARA A DASHBOARD ==================== */
static void enviar_telemetria(void) {
    char msg[96];
    snprintf(msg, sizeof(msg),
        "T:%u,H:%u,S:%u,W:%u,AT:%u,AS:%u,AH:%u,FAN:%u,PUMP:%u,PTC:%u,WARN:%s\n",
        temp_c, hum_ar, solo_pct, agua_nivel,
        alvo_temp, alvo_solo, alvo_hum_max,
        fan_pct, pump_on, ptc_on, warn_str);
    uart_puts(msg);
}

/* ==================== BOTÕES LOCAIS (SW1, SW2, SW3) ==================== */
static void ler_botoes(void) {
    static uint32_t last_btn = 0;
    if ((millis() - last_btn) < 220) return;

    if (!(PIND & (1 << BTN_MENU_PIN))) {
        edit_mode = (edit_mode + 1) % 4;
        last_btn = millis();
    } else if (!(PIND & (1 << BTN_UP_PIN))) {
        if (edit_mode == 1 && alvo_temp < 40)          alvo_temp++;
        else if (edit_mode == 2 && alvo_solo <= 85)    alvo_solo += 5;
        else if (edit_mode == 3 && alvo_hum_max <= 90) alvo_hum_max += 5;
        last_btn = millis();
    } else if (!(PIND & (1 << BTN_DOWN_PIN))) {
        if (edit_mode == 1 && alvo_temp > 15)          alvo_temp--;
        else if (edit_mode == 2 && alvo_solo >= 15)    alvo_solo -= 5;
        else if (edit_mode == 3 && alvo_hum_max >= 45) alvo_hum_max -= 5;
        last_btn = millis();
    }
}

/* ==================== ATUALIZAÇÃO DO LCD 16x2 ==================== */
static void atualizar_lcd(void) {
    char l1[17], l2[17];
    const char *w_txt[] = {"VZ", "BX", "MD", "AT"};

    // Formato exato de 16 caracteres (suporta 0..100% no solo sem cortar dígitos)
    snprintf(l1, sizeof(l1), "T:%2uC H:%2u%% S%3u", temp_c, hum_ar, solo_pct);

    if (edit_mode == 1) {
        snprintf(l2, sizeof(l2), ">Alvo Temp: %2uC ", alvo_temp);
    } else if (edit_mode == 2) {
        snprintf(l2, sizeof(l2), ">Solo Min:  %2u%% ", alvo_solo);
    } else if (edit_mode == 3) {
        snprintf(l2, sizeof(l2), ">Ar Max:    %2u%% ", alvo_hum_max);
    } else if (agua_nivel == 0) {
        snprintf(l2, sizeof(l2), "!! SEM AGUA !!  ");
    } else if (strcmp(warn_str, "AR_SECO") == 0) {
        snprintf(l2, sizeof(l2), "AVISO: AR SECO  ");
    } else {
        snprintf(l2, sizeof(l2), "A:%2uC S:%2u%% W:%s", alvo_temp, alvo_solo, w_txt[agua_nivel]);
    }

    lcd_set_cursor(0, 0); lcd_print(l1);
    lcd_set_cursor(1, 0); lcd_print(l2);
}

/* ==================== FUNÇÃO PRINCIPAL ==================== */
int main(void) {
    // Saídas: LED 1 Hz (PD3), Bomba (PD4) e Aquecedores PTC (PB0)
    DDRD |= (1 << LED_1HZ_PIN) | (1 << PUMP_PIN);
    DDRB |= (1 << PTC_PIN);

    // Entradas: Botões com pull-up interno ativado (PD5, PD6, PD7)
    DDRD &= ~((1 << BTN_MENU_PIN) | (1 << BTN_UP_PIN) | (1 << BTN_DOWN_PIN));
    PORTD |= (1 << BTN_MENU_PIN) | (1 << BTN_UP_PIN) | (1 << BTN_DOWN_PIN);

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

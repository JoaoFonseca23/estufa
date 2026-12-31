#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>

int main(void) {
    // Configura o pino PD3 (pino físico 5) como saída
    DDRD |= (1 << PD3);

    while (1) {
        PORTD ^= (1 << PD3); // Inverte o estado do LED (liga/desliga)
        _delay_ms(1000);     // Aguarda 1 segundo
    }

    return 0;
}

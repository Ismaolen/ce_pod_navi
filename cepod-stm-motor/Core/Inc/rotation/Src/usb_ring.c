//
// Created by dondo on 11/11/25.
//

#include "rotation/Inc/usb_ring.h"

void usb_tx_service(void)
{
    if (!cdc_ready()) return;

    // Zuerst ZLP nachreichen, wenn noch offen und CDC frei
    if (pend_zlp) {
        if (CDC_Transmit_FS(NULL, 0) == USBD_OK) {
            pend_zlp = 0;
        }
        return; // pro call max eine Aktion
    }

    // Nächste Payload bis zu 64 B coalescen
    if (_ring_count() == 0) return;

    uint8_t pkt[USB_MAX_PKT];
    uint16_t n = 0;
    while ((n < USB_MAX_PKT) && _ring_pop_byte(&pkt[n])) {
        n++;
    }

    // Senden (non-blocking)
    if (CDC_Transmit_FS(pkt, n) == USBD_OK) {
        // Falls exakt 64 B und Ring jetzt leer -> ZLP vormerken
        if (n == USB_MAX_PKT && _ring_count() == 0) {
            pend_zlp = 1;
        }
    } else {
        // USB BUSY: zurücklegen (einfachste Variante: tail zurückrollen)
        // -> so verlieren wir nichts; beim nächsten Service kommt neuer Versuch
        // Achtung: zurückrollen in umgekehrter Reihenfolge
        while (n--) {
            tx_tail = (uint16_t)((tx_tail + USB_TX_RING_SIZE - 1u) % USB_TX_RING_SIZE);
            tx_ring[tx_tail] = pkt[n];
        }
    }
}



int _write(int file, char *ptr, int len)
{
    (void)file;
    const uint8_t *p = (const uint8_t*)ptr;
    uint32_t start = HAL_GetTick();

    int remaining = len;
    while (remaining > 0) {
        // CRLF-Konvertierung: \n -> \r\n (für Terminal-Kompatibilität)
        uint8_t b = *p++;
        if (b == '\n') {
            // 2 Bytes platz nötig
            while (_ring_free() < 2) {
                usb_tx_service();
                if ((HAL_GetTick() - start) >= USB_WRITE_TIMEOUT) {
                    // Best-Effort: abbrechen, Rest verwerfen
                    return (len - remaining);
                }
            }
            _ring_push_byte('\r');
            _ring_push_byte('\n');
        } else {
            // 1 Byte platz nötig
            while (_ring_free() < 1) {
                usb_tx_service();
                if ((HAL_GetTick() - start) >= USB_WRITE_TIMEOUT) {
                    return (len - remaining);
                }
            }
            _ring_push_byte(b);
        }

        remaining--;
        // Während langer Outputs schon mal service aufrufen
        if ((remaining & 0x0F) == 0) usb_tx_service();
    }

    // Optional: sofort anschieben
    usb_tx_service();
    return len;
}



void usb_friendly_delay(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) {
        usb_tx_service();          // CDC pumpen
        __NOP(); __NOP(); __NOP(); // winzige Entlastung (oder __WFI(); falls erlaubt)
    }
}


#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Криптография канала узел <-> дисплей (AES-128-CCM через PSA, тег 8 байт).
// Не зависит от ESP-IDF - проверяется на хосте (tools/test_link_crypto.c).
// Одинаковый файл в d4-obd-node и d4-display. Формат кадров - espnow_link.c.

#define LC_SESSION_LEN 8
#define LC_TAG_LEN     8
#define LC_MAC_LEN     6
#define LC_DATA_HDR    (1 + LC_SESSION_LEN + 4) // kind + session + ctr
#define LC_HELLO_LEN   (1 + LC_SESSION_LEN + LC_TAG_LEN)
#define LC_KIND_DATA   0x01
#define LC_KIND_HELLO  0x02

// secret - общий ключ (16 байт). Выводит AES-ключ SHA-256("d4-aead-v1"||secret).
bool lc_init(const uint8_t secret[16]);

// HELLO: [kind][session][tag]; tag подписывает kind+session+MAC отправителя.
bool lc_hello_make(const uint8_t session[LC_SESSION_LEN], const uint8_t src_mac[LC_MAC_LEN],
                   uint8_t out[LC_HELLO_LEN]);
bool lc_hello_verify(const uint8_t *frame, size_t len, const uint8_t src_mac[LC_MAC_LEN]);

// DATA: [kind][session][ctr u32 LE][шифртекст][tag]. Возвращает длину кадра, 0 при ошибке.
size_t lc_data_seal(const uint8_t session[LC_SESSION_LEN], uint32_t ctr, const void *msg, size_t msg_len,
                    uint8_t *out, size_t out_size);
// Разбирает заголовок (без проверки подлинности): session/ctr. false - кадр не DATA или короткий.
bool lc_data_header(const uint8_t *frame, size_t len, uint8_t session[LC_SESSION_LEN], uint32_t *ctr);
// Проверяет подлинность и расшифровывает. Возвращает длину сообщения или -1.
int lc_data_open(const uint8_t *frame, size_t len, uint8_t *msg_out, size_t msg_size);

#include "link_crypto.h"
#include <string.h>
#include "psa/crypto.h"

#define NONCE_LEN  13
#define HELLO_CTR  0xFFFFFFFFu
#define AEAD_ALG   PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, LC_TAG_LEN)

static psa_key_id_t s_key;

static void make_nonce(uint8_t *n, const uint8_t *session, uint32_t ctr) {
    memcpy(n, session, LC_SESSION_LEN);
    n[8] = (uint8_t)ctr;
    n[9] = (uint8_t)(ctr >> 8);
    n[10] = (uint8_t)(ctr >> 16);
    n[11] = (uint8_t)(ctr >> 24);
    n[12] = 0;
}

bool lc_init(const uint8_t secret[16]) {
    if (psa_crypto_init() != PSA_SUCCESS) return false;
    uint8_t buf[10 + 16];
    memcpy(buf, "d4-aead-v1", 10);
    memcpy(buf + 10, secret, 16);
    uint8_t h[32];
    size_t hl = 0;
    if (psa_hash_compute(PSA_ALG_SHA_256, buf, sizeof(buf), h, sizeof(h), &hl) != PSA_SUCCESS) return false;
    psa_key_attributes_t a = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_usage_flags(&a, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&a, AEAD_ALG);
    psa_set_key_type(&a, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&a, 128);
    psa_status_t st = psa_import_key(&a, h, 16, &s_key);
    memset(h, 0, sizeof(h));
    memset(buf, 0, sizeof(buf));
    return st == PSA_SUCCESS;
}

static void hello_ad(uint8_t *ad, const uint8_t *session, const uint8_t *mac) {
    ad[0] = LC_KIND_HELLO;
    memcpy(ad + 1, session, LC_SESSION_LEN);
    memcpy(ad + 1 + LC_SESSION_LEN, mac, LC_MAC_LEN);
}

bool lc_hello_make(const uint8_t session[LC_SESSION_LEN], const uint8_t src_mac[LC_MAC_LEN], uint8_t out[LC_HELLO_LEN]) {
    uint8_t ad[1 + LC_SESSION_LEN + LC_MAC_LEN], nonce[NONCE_LEN];
    hello_ad(ad, session, src_mac);
    make_nonce(nonce, session, HELLO_CTR);
    out[0] = LC_KIND_HELLO;
    memcpy(out + 1, session, LC_SESSION_LEN);
    size_t ol = 0;
    return psa_aead_encrypt(s_key, AEAD_ALG, nonce, NONCE_LEN, ad, sizeof(ad), NULL, 0, out + 1 + LC_SESSION_LEN,
                            LC_TAG_LEN, &ol) == PSA_SUCCESS;
}

bool lc_hello_verify(const uint8_t *frame, size_t len, const uint8_t src_mac[LC_MAC_LEN]) {
    if (len != LC_HELLO_LEN || frame[0] != LC_KIND_HELLO) return false;
    uint8_t ad[1 + LC_SESSION_LEN + LC_MAC_LEN], nonce[NONCE_LEN];
    hello_ad(ad, frame + 1, src_mac);
    make_nonce(nonce, frame + 1, HELLO_CTR);
    size_t ol = 0;
    return psa_aead_decrypt(s_key, AEAD_ALG, nonce, NONCE_LEN, ad, sizeof(ad), frame + 1 + LC_SESSION_LEN, LC_TAG_LEN,
                            NULL, 0, &ol) == PSA_SUCCESS;
}

size_t lc_data_seal(const uint8_t session[LC_SESSION_LEN], uint32_t ctr, const void *msg, size_t msg_len, uint8_t *out,
                    size_t out_size) {
    if (ctr == 0 || ctr == HELLO_CTR || out_size < LC_DATA_HDR + msg_len + LC_TAG_LEN) return 0;
    out[0] = LC_KIND_DATA;
    memcpy(out + 1, session, LC_SESSION_LEN);
    out[9] = (uint8_t)ctr;
    out[10] = (uint8_t)(ctr >> 8);
    out[11] = (uint8_t)(ctr >> 16);
    out[12] = (uint8_t)(ctr >> 24);
    uint8_t nonce[NONCE_LEN];
    make_nonce(nonce, session, ctr);
    size_t ol = 0;
    if (psa_aead_encrypt(s_key, AEAD_ALG, nonce, NONCE_LEN, out, LC_DATA_HDR, msg, msg_len, out + LC_DATA_HDR,
                         out_size - LC_DATA_HDR, &ol) != PSA_SUCCESS) {
        return 0;
    }
    return LC_DATA_HDR + ol;
}

bool lc_data_header(const uint8_t *frame, size_t len, uint8_t session[LC_SESSION_LEN], uint32_t *ctr) {
    if (len < LC_DATA_HDR + LC_TAG_LEN || frame[0] != LC_KIND_DATA) return false;
    memcpy(session, frame + 1, LC_SESSION_LEN);
    *ctr = (uint32_t)frame[9] | ((uint32_t)frame[10] << 8) | ((uint32_t)frame[11] << 16) | ((uint32_t)frame[12] << 24);
    return *ctr != 0 && *ctr != HELLO_CTR;
}

int lc_data_open(const uint8_t *frame, size_t len, uint8_t *msg_out, size_t msg_size) {
    uint8_t session[LC_SESSION_LEN];
    uint32_t ctr;
    if (!lc_data_header(frame, len, session, &ctr)) return -1;
    size_t ct_len = len - LC_DATA_HDR;
    if (ct_len - LC_TAG_LEN > msg_size) return -1;
    uint8_t nonce[NONCE_LEN];
    make_nonce(nonce, session, ctr);
    size_t pl = 0;
    if (psa_aead_decrypt(s_key, AEAD_ALG, nonce, NONCE_LEN, frame, LC_DATA_HDR, frame + LC_DATA_HDR, ct_len, msg_out,
                         msg_size, &pl) != PSA_SUCCESS) {
        return -1;
    }
    return (int)pl;
}

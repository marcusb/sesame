#include "psa_crypto_mw320.h"

#include <errno.h>
#include <psa/crypto.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/crypto/crypto.h>
#include <zephyr/device.h>
#include <zephyr/sys/atomic.h>

#define MW320_AES_BLOCK_SIZE 16U

static const struct device* const aes_dev = DEVICE_DT_GET(DT_NODELABEL(aes0));
static atomic_t hw_op_count;

uint32_t mw320_psa_hw_op_count(void) {
    return (uint32_t)atomic_get(&hw_op_count);
}

static bool mw320_psa_check_aes_key(const psa_key_attributes_t* attributes,
                                    const uint8_t* key_buffer,
                                    size_t key_buffer_size) {
    if (!device_is_ready(aes_dev)) {
        return false;
    }

    if (psa_get_key_type(attributes) != PSA_KEY_TYPE_AES) {
        return false;
    }

    if (key_buffer == NULL ||
        (key_buffer_size != 16U && key_buffer_size != 24U &&
         key_buffer_size != 32U)) {
        return false;
    }

    return true;
}

static bool mw320_psa_map_cipher_alg(psa_algorithm_t alg,
                                     enum cipher_mode* mode, size_t* iv_len) {
    switch (alg) {
        case PSA_ALG_ECB_NO_PADDING:
            *mode = CRYPTO_CIPHER_MODE_ECB;
            *iv_len = 0U;
            return true;
        case PSA_ALG_CBC_NO_PADDING:
            *mode = CRYPTO_CIPHER_MODE_CBC;
            *iv_len = MW320_AES_BLOCK_SIZE;
            return true;
        case PSA_ALG_CTR:
            *mode = CRYPTO_CIPHER_MODE_CTR;
            *iv_len = MW320_AES_BLOCK_SIZE;
            return true;
        default:
            return false;
    }
}

psa_status_t mw320_psa_cipher_encrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* iv,
    size_t iv_length, const uint8_t* input, size_t input_length,
    uint8_t* output, size_t output_size, size_t* output_length) {
    enum cipher_mode mode;
    size_t expected_iv_len = 0U;

    if (!mw320_psa_check_aes_key(attributes, key_buffer, key_buffer_size) ||
        !mw320_psa_map_cipher_alg(alg, &mode, &expected_iv_len)) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (iv_length != expected_iv_len || (expected_iv_len > 0U && iv == NULL)) {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if ((mode == CRYPTO_CIPHER_MODE_ECB || mode == CRYPTO_CIPHER_MODE_CBC) &&
        (input_length % MW320_AES_BLOCK_SIZE) != 0U) {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (output_size < input_length) {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    struct cipher_ctx ctx = {
        .keylen = key_buffer_size,
        .key.bit_stream = (uint8_t*)key_buffer,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS |
                 CAP_NO_IV_PREFIX,
    };

    if (mode == CRYPTO_CIPHER_MODE_CTR) {
        ctx.mode_params.ctr_info.ctr_len = 128U;
    }

    if (cipher_begin_session(aes_dev, &ctx, CRYPTO_CIPHER_ALGO_AES, mode,
                             CRYPTO_CIPHER_OP_ENCRYPT) != 0) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    struct cipher_pkt pkt = {
        .in_buf = (uint8_t*)input,
        .in_len = (int)input_length,
        .out_buf = output,
        .out_buf_max = (int)output_size,
    };

    int rc;
    switch (mode) {
        case CRYPTO_CIPHER_MODE_ECB:
            rc = cipher_block_op(&ctx, &pkt);
            break;
        case CRYPTO_CIPHER_MODE_CBC:
            rc = cipher_cbc_op(&ctx, &pkt, (uint8_t*)iv);
            break;
        case CRYPTO_CIPHER_MODE_CTR:
            rc = cipher_ctr_op(&ctx, &pkt, (uint8_t*)iv);
            break;
        default:
            rc = -ENOTSUP;
            break;
    }

    cipher_free_session(aes_dev, &ctx);

    if (rc != 0) {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    atomic_inc(&hw_op_count);
    *output_length = (size_t)pkt.out_len;
    return PSA_SUCCESS;
}

psa_status_t mw320_psa_cipher_decrypt(const psa_key_attributes_t* attributes,
                                      const uint8_t* key_buffer,
                                      size_t key_buffer_size,
                                      psa_algorithm_t alg, const uint8_t* input,
                                      size_t input_length, uint8_t* output,
                                      size_t output_size,
                                      size_t* output_length) {
    enum cipher_mode mode;
    size_t expected_iv_len = 0U;

    if (!mw320_psa_check_aes_key(attributes, key_buffer, key_buffer_size) ||
        !mw320_psa_map_cipher_alg(alg, &mode, &expected_iv_len)) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (input_length < expected_iv_len ||
        (input_length > 0U && input == NULL)) {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    const uint8_t* iv = (expected_iv_len > 0U) ? input : NULL;
    const uint8_t* ct = input + expected_iv_len;
    size_t ct_len = input_length - expected_iv_len;

    if ((mode == CRYPTO_CIPHER_MODE_ECB || mode == CRYPTO_CIPHER_MODE_CBC) &&
        (ct_len % MW320_AES_BLOCK_SIZE) != 0U) {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (output_size < ct_len) {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    struct cipher_ctx ctx = {
        .keylen = key_buffer_size,
        .key.bit_stream = (uint8_t*)key_buffer,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS |
                 CAP_NO_IV_PREFIX,
    };

    if (mode == CRYPTO_CIPHER_MODE_CTR) {
        ctx.mode_params.ctr_info.ctr_len = 128U;
    }

    if (cipher_begin_session(aes_dev, &ctx, CRYPTO_CIPHER_ALGO_AES, mode,
                             CRYPTO_CIPHER_OP_DECRYPT) != 0) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    struct cipher_pkt pkt = {
        .in_buf = (uint8_t*)ct,
        .in_len = (int)ct_len,
        .out_buf = output,
        .out_buf_max = (int)output_size,
    };

    int rc;
    switch (mode) {
        case CRYPTO_CIPHER_MODE_ECB:
            rc = cipher_block_op(&ctx, &pkt);
            break;
        case CRYPTO_CIPHER_MODE_CBC:
            rc = cipher_cbc_op(&ctx, &pkt, (uint8_t*)iv);
            break;
        case CRYPTO_CIPHER_MODE_CTR:
            rc = cipher_ctr_op(&ctx, &pkt, (uint8_t*)iv);
            break;
        default:
            rc = -ENOTSUP;
            break;
    }

    cipher_free_session(aes_dev, &ctx);

    if (rc != 0) {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    atomic_inc(&hw_op_count);
    *output_length = (size_t)pkt.out_len;
    return PSA_SUCCESS;
}

psa_status_t mw320_psa_aead_encrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* nonce,
    size_t nonce_length, const uint8_t* additional_data,
    size_t additional_data_length, const uint8_t* plaintext,
    size_t plaintext_length, uint8_t* ciphertext, size_t ciphertext_size,
    size_t* ciphertext_length) {
    if (!mw320_psa_check_aes_key(attributes, key_buffer, key_buffer_size)) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (PSA_ALG_AEAD_WITH_DEFAULT_LENGTH_TAG(alg) != PSA_ALG_CCM) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    size_t tag_len = PSA_ALG_AEAD_GET_TAG_LENGTH(alg);
    if ((tag_len != 4U && tag_len != 8U && tag_len != 16U) ||
        nonce_length < 7U || nonce_length > 13U) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (plaintext_length == 0U && additional_data_length == 0U) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (ciphertext_size < plaintext_length + tag_len) {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    struct cipher_ctx ctx = {
        .keylen = key_buffer_size,
        .key.bit_stream = (uint8_t*)key_buffer,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS,
        .mode_params.ccm_info =
            {
                .tag_len = (uint16_t)tag_len,
                .nonce_len = (uint16_t)nonce_length,
            },
    };

    if (cipher_begin_session(aes_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                             CRYPTO_CIPHER_MODE_CCM,
                             CRYPTO_CIPHER_OP_ENCRYPT) != 0) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    uint8_t tag_buf[16];
    struct cipher_pkt pkt = {
        .in_buf = (uint8_t*)plaintext,
        .in_len = (int)plaintext_length,
        .out_buf = ciphertext,
        .out_buf_max = (int)plaintext_length,
    };
    struct cipher_aead_pkt aead_pkt = {
        .ad = (uint8_t*)additional_data,
        .ad_len = (uint32_t)additional_data_length,
        .tag = tag_buf,
        .pkt = &pkt,
    };

    int rc = cipher_ccm_op(&ctx, &aead_pkt, (uint8_t*)nonce);
    cipher_free_session(aes_dev, &ctx);

    if (rc != 0) {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    memcpy(ciphertext + plaintext_length, tag_buf, tag_len);
    atomic_inc(&hw_op_count);
    *ciphertext_length = plaintext_length + tag_len;
    return PSA_SUCCESS;
}

psa_status_t mw320_psa_aead_decrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* nonce,
    size_t nonce_length, const uint8_t* additional_data,
    size_t additional_data_length, const uint8_t* ciphertext,
    size_t ciphertext_length, uint8_t* plaintext, size_t plaintext_size,
    size_t* plaintext_length) {
    if (!mw320_psa_check_aes_key(attributes, key_buffer, key_buffer_size)) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (PSA_ALG_AEAD_WITH_DEFAULT_LENGTH_TAG(alg) != PSA_ALG_CCM) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    size_t tag_len = PSA_ALG_AEAD_GET_TAG_LENGTH(alg);
    if ((tag_len != 4U && tag_len != 8U && tag_len != 16U) ||
        nonce_length < 7U || nonce_length > 13U) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (ciphertext_length < tag_len) {
        return PSA_ERROR_INVALID_SIGNATURE;
    }

    size_t msg_len = ciphertext_length - tag_len;
    if (msg_len == 0U && additional_data_length == 0U) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (plaintext_size < msg_len) {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    struct cipher_ctx ctx = {
        .keylen = key_buffer_size,
        .key.bit_stream = (uint8_t*)key_buffer,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS,
        .mode_params.ccm_info =
            {
                .tag_len = (uint16_t)tag_len,
                .nonce_len = (uint16_t)nonce_length,
            },
    };

    if (cipher_begin_session(aes_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                             CRYPTO_CIPHER_MODE_CCM,
                             CRYPTO_CIPHER_OP_DECRYPT) != 0) {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    uint8_t tag_buf[16];
    memcpy(tag_buf, ciphertext + msg_len, tag_len);

    struct cipher_pkt pkt = {
        .in_buf = (uint8_t*)ciphertext,
        .in_len = (int)msg_len,
        .out_buf = plaintext,
        .out_buf_max = (int)msg_len,
    };
    struct cipher_aead_pkt aead_pkt = {
        .ad = (uint8_t*)additional_data,
        .ad_len = (uint32_t)additional_data_length,
        .tag = tag_buf,
        .pkt = &pkt,
    };

    int rc = cipher_ccm_op(&ctx, &aead_pkt, (uint8_t*)nonce);
    cipher_free_session(aes_dev, &ctx);

    if (rc != 0) {
        if (msg_len > 0U && plaintext != NULL) {
            memset(plaintext, 0, msg_len);
        }
        *plaintext_length = 0U;
        if (rc == -EIO) {
            atomic_inc(&hw_op_count);
            return PSA_ERROR_INVALID_SIGNATURE;
        }
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    atomic_inc(&hw_op_count);
    *plaintext_length = msg_len;
    return PSA_SUCCESS;
}

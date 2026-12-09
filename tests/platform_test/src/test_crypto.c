#include <psa/crypto.h>
#include <string.h>
#include <zephyr/crypto/crypto.h>
#include <zephyr/device.h>
#include <zephyr/ztest.h>

#include "psa_crypto_mw320.h"

static const struct device* const crypto_dev =
    DEVICE_DT_GET(DT_NODELABEL(aes0));

static void* crypto_setup(void) {
    zassert_true(device_is_ready(crypto_dev), "AES crypto device not ready");
    return NULL;
}

ZTEST_SUITE(mw320_crypto, NULL, crypto_setup, NULL, NULL, NULL);

/* NIST FIPS-197 Appendix B: AES-128 ECB */
ZTEST(mw320_crypto, test_aes128_ecb) {
    static const uint8_t key[16] = {0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae,
                                    0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88,
                                    0x09, 0xcf, 0x4f, 0x3c};
    static const uint8_t pt[16] = {0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a,
                                   0x30, 0x8d, 0x31, 0x31, 0x98, 0xa2,
                                   0xe0, 0x37, 0x07, 0x34};
    static const uint8_t expected_ct[16] = {0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc,
                                            0x09, 0xfb, 0xdc, 0x11, 0x85, 0x97,
                                            0x19, 0x6a, 0x0b, 0x32};

    uint8_t ct[16] = {0};
    uint8_t dec[16] = {0};

    struct cipher_ctx ctx = {
        .keylen = sizeof(key),
        .key.bit_stream = (uint8_t*)key,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS,
    };
    struct cipher_pkt enc_pkt = {
        .in_buf = (uint8_t*)pt,
        .in_len = sizeof(pt),
        .out_buf = ct,
        .out_buf_max = sizeof(ct),
    };

    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_ECB,
                                    CRYPTO_CIPHER_OP_ENCRYPT));
    zassert_ok(cipher_block_op(&ctx, &enc_pkt));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(ct, expected_ct, sizeof(expected_ct),
                      "ct[0..3]=%02x%02x%02x%02x", ct[0], ct[1], ct[2], ct[3]);

    struct cipher_pkt dec_pkt = {
        .in_buf = ct,
        .in_len = sizeof(ct),
        .out_buf = dec,
        .out_buf_max = sizeof(dec),
    };
    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_ECB,
                                    CRYPTO_CIPHER_OP_DECRYPT));
    zassert_ok(cipher_block_op(&ctx, &dec_pkt));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(dec, pt, sizeof(pt));
}

/* NIST FIPS-197 Appendix C.3: AES-256 ECB */
ZTEST(mw320_crypto, test_aes256_ecb) {
    static const uint8_t key[32] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a,
        0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15,
        0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f};
    static const uint8_t pt[16] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55,
                                   0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb,
                                   0xcc, 0xdd, 0xee, 0xff};
    static const uint8_t expected_ct[16] = {0x8e, 0xa2, 0xb7, 0xca, 0x51, 0x67,
                                            0x45, 0xbf, 0xea, 0xfc, 0x49, 0x90,
                                            0x4b, 0x49, 0x60, 0x89};

    uint8_t ct[16] = {0};
    struct cipher_ctx ctx = {
        .keylen = sizeof(key),
        .key.bit_stream = (uint8_t*)key,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS,
    };
    struct cipher_pkt pkt = {
        .in_buf = (uint8_t*)pt,
        .in_len = sizeof(pt),
        .out_buf = ct,
        .out_buf_max = sizeof(ct),
    };

    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_ECB,
                                    CRYPTO_CIPHER_OP_ENCRYPT));
    zassert_ok(cipher_block_op(&ctx, &pkt));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(ct, expected_ct, sizeof(expected_ct),
                      "ct[0..3]=%02x%02x%02x%02x", ct[0], ct[1], ct[2], ct[3]);
}

/* NIST SP 800-38A F.2.1: AES-128 CBC */
ZTEST(mw320_crypto, test_aes128_cbc) {
    static const uint8_t key[16] = {0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae,
                                    0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88,
                                    0x09, 0xcf, 0x4f, 0x3c};
    static const uint8_t iv[16] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05,
                                   0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
                                   0x0c, 0x0d, 0x0e, 0x0f};
    static const uint8_t pt[32] = {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e,
        0x11, 0x73, 0x93, 0x17, 0x2a, 0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03,
        0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51};
    static const uint8_t expected_ct[32] = {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46, 0xce, 0xe9, 0x8e,
        0x9b, 0x12, 0xe9, 0x19, 0x7d, 0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72,
        0x19, 0xee, 0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2};

    uint8_t ct[32] = {0};
    uint8_t dec[32] = {0};

    struct cipher_ctx ctx = {
        .keylen = sizeof(key),
        .key.bit_stream = (uint8_t*)key,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS |
                 CAP_NO_IV_PREFIX,
    };
    struct cipher_pkt enc_pkt = {
        .in_buf = (uint8_t*)pt,
        .in_len = sizeof(pt),
        .out_buf = ct,
        .out_buf_max = sizeof(ct),
    };

    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_CBC,
                                    CRYPTO_CIPHER_OP_ENCRYPT));
    zassert_ok(cipher_cbc_op(&ctx, &enc_pkt, (uint8_t*)iv));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(ct, expected_ct, sizeof(expected_ct),
                      "ct[0..3]=%02x%02x%02x%02x", ct[0], ct[1], ct[2], ct[3]);

    struct cipher_pkt dec_pkt = {
        .in_buf = ct,
        .in_len = sizeof(ct),
        .out_buf = dec,
        .out_buf_max = sizeof(dec),
    };
    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_CBC,
                                    CRYPTO_CIPHER_OP_DECRYPT));
    zassert_ok(cipher_cbc_op(&ctx, &dec_pkt, (uint8_t*)iv));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(dec, pt, sizeof(pt));
}

/* AES-128 CCM (13-byte nonce, 16-byte tag, as used by Matter) + tamper check */
ZTEST(mw320_crypto, test_aes128_ccm_and_tamper_reject) {
    static const uint8_t key[16] = {0x40, 0x41, 0x42, 0x43, 0x44, 0x45,
                                    0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b,
                                    0x4c, 0x4d, 0x4e, 0x4f};
    static const uint8_t nonce[13] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16,
                                      0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c};
    static const uint8_t aad[10] = {0x00, 0x01, 0x02, 0x03, 0x04,
                                    0x05, 0x06, 0x07, 0x08, 0x09};
    static const uint8_t pt[23] = "Hello MW320 AES-CCM hw!";

    uint8_t ct[23] = {0};
    uint8_t dec[23] = {0};
    uint8_t tag[16] = {0};

    struct cipher_ctx ctx = {
        .keylen = sizeof(key),
        .key.bit_stream = (uint8_t*)key,
        .flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS,
        .mode_params.ccm_info =
            {
                .tag_len = sizeof(tag),
                .nonce_len = sizeof(nonce),
            },
    };

    struct cipher_pkt enc_pkt = {
        .in_buf = (uint8_t*)pt,
        .in_len = sizeof(pt),
        .out_buf = ct,
        .out_buf_max = sizeof(ct),
    };
    struct cipher_aead_pkt enc_aead = {
        .ad = (uint8_t*)aad,
        .ad_len = sizeof(aad),
        .tag = tag,
        .pkt = &enc_pkt,
    };

    static const uint8_t expected_ct[23] = {
        0x01, 0xd5, 0x13, 0xe2, 0x55, 0x81, 0xad, 0x47, 0x71, 0x73, 0xd8, 0x9d,
        0x13, 0x25, 0xd6, 0x63, 0x29, 0x92, 0x82, 0x0c, 0xf2, 0x86, 0x5b};
    static const uint8_t expected_tag[16] = {0x79, 0x3a, 0x63, 0xbe, 0xdb, 0xa0,
                                             0x61, 0x2c, 0x7b, 0xa7, 0xc4, 0xaf,
                                             0x31, 0xd8, 0x39, 0x87};

    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_CCM,
                                    CRYPTO_CIPHER_OP_ENCRYPT));
    zassert_ok(cipher_ccm_op(&ctx, &enc_aead, (uint8_t*)nonce));
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
    zassert_mem_equal(ct, expected_ct, sizeof(expected_ct),
                      "CCM ct[0..3]=%02x%02x%02x%02x", ct[0], ct[1], ct[2],
                      ct[3]);
    zassert_mem_equal(tag, expected_tag, sizeof(expected_tag),
                      "CCM tag[0..3]=%02x%02x%02x%02x", tag[0], tag[1], tag[2],
                      tag[3]);

    /* Decrypt and verify tag */
    struct cipher_pkt dec_pkt = {
        .in_buf = ct,
        .in_len = sizeof(ct),
        .out_buf = dec,
        .out_buf_max = sizeof(dec),
    };
    struct cipher_aead_pkt dec_aead = {
        .ad = (uint8_t*)aad,
        .ad_len = sizeof(aad),
        .tag = tag,
        .pkt = &dec_pkt,
    };
    zassert_ok(cipher_begin_session(crypto_dev, &ctx, CRYPTO_CIPHER_ALGO_AES,
                                    CRYPTO_CIPHER_MODE_CCM,
                                    CRYPTO_CIPHER_OP_DECRYPT));
    zassert_ok(cipher_ccm_op(&ctx, &dec_aead, (uint8_t*)nonce));
    zassert_mem_equal(dec, pt, sizeof(pt));

    /* Flip 1 bit in tag and verify hardware rejects it */
    tag[0] ^= 0x01U;
    zassert_not_equal(cipher_ccm_op(&ctx, &dec_aead, (uint8_t*)nonce), 0,
                      "Tampered CCM tag was accepted!");
    zassert_ok(cipher_free_session(crypto_dev, &ctx));
}

ZTEST(mw320_crypto, test_psa_aes128_ccm_hw_and_tamper) {
    static const uint8_t key[16] = {0x40, 0x41, 0x42, 0x43, 0x44, 0x45,
                                    0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b,
                                    0x4c, 0x4d, 0x4e, 0x4f};
    static const uint8_t nonce[13] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16,
                                      0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c};
    static const uint8_t aad[10] = {0x00, 0x01, 0x02, 0x03, 0x04,
                                    0x05, 0x06, 0x07, 0x08, 0x09};
    static const uint8_t pt[23] = "Hello MW320 AES-CCM hw!";
    static const uint8_t expected_ct[23] = {
        0x01, 0xd5, 0x13, 0xe2, 0x55, 0x81, 0xad, 0x47, 0x71, 0x73, 0xd8, 0x9d,
        0x13, 0x25, 0xd6, 0x63, 0x29, 0x92, 0x82, 0x0c, 0xf2, 0x86, 0x5b};
    static const uint8_t expected_tag[16] = {0x79, 0x3a, 0x63, 0xbe, 0xdb, 0xa0,
                                             0x61, 0x2c, 0x7b, 0xa7, 0xc4, 0xaf,
                                             0x31, 0xd8, 0x39, 0x87};

    zassert_equal(psa_crypto_init(), PSA_SUCCESS);

    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attr, 128);
    psa_set_key_usage_flags(&attr,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attr, PSA_ALG_CCM);

    psa_key_id_t key_id = 0;
    zassert_equal(psa_import_key(&attr, key, sizeof(key), &key_id),
                  PSA_SUCCESS);

    uint8_t ct_tag[sizeof(pt) + 16] = {0};
    size_t ct_tag_len = 0;
    uint32_t before = mw320_psa_hw_op_count();

    zassert_equal(psa_aead_encrypt(key_id, PSA_ALG_CCM, nonce, sizeof(nonce),
                                   aad, sizeof(aad), pt, sizeof(pt), ct_tag,
                                   sizeof(ct_tag), &ct_tag_len),
                  PSA_SUCCESS);
    zassert_equal(ct_tag_len, sizeof(pt) + 16U);
    zassert_equal(mw320_psa_hw_op_count(), before + 1U,
                  "PSA CCM encrypt did not dispatch to MW320 hardware");
    zassert_mem_equal(ct_tag, expected_ct, sizeof(expected_ct));
    zassert_mem_equal(ct_tag + sizeof(pt), expected_tag, sizeof(expected_tag));

    uint8_t dec[sizeof(pt)] = {0};
    size_t dec_len = 0;
    zassert_equal(psa_aead_decrypt(key_id, PSA_ALG_CCM, nonce, sizeof(nonce),
                                   aad, sizeof(aad), ct_tag, ct_tag_len, dec,
                                   sizeof(dec), &dec_len),
                  PSA_SUCCESS);
    zassert_equal(dec_len, sizeof(pt));
    zassert_equal(mw320_psa_hw_op_count(), before + 2U,
                  "PSA CCM decrypt did not dispatch to MW320 hardware");
    zassert_mem_equal(dec, pt, sizeof(pt));

    /* Tamper tag and confirm PSA_ERROR_INVALID_SIGNATURE */
    ct_tag[sizeof(pt)] ^= 0x01U;
    zassert_equal(psa_aead_decrypt(key_id, PSA_ALG_CCM, nonce, sizeof(nonce),
                                   aad, sizeof(aad), ct_tag, ct_tag_len, dec,
                                   sizeof(dec), &dec_len),
                  PSA_ERROR_INVALID_SIGNATURE);
    zassert_equal(mw320_psa_hw_op_count(), before + 3U);

    psa_destroy_key(key_id);
}

ZTEST(mw320_crypto, test_psa_aes128_ccm_sw_fallback) {
    static const uint8_t key[16] = {0x40, 0x41, 0x42, 0x43, 0x44, 0x45,
                                    0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b,
                                    0x4c, 0x4d, 0x4e, 0x4f};
    static const uint8_t nonce[13] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16,
                                      0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c};
    static const uint8_t aad[4] = {0xaa, 0xbb, 0xcc, 0xdd};
    static const uint8_t pt[16] = "12-byte tag CCM!";
    const psa_algorithm_t alg =
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 12);

    zassert_equal(psa_crypto_init(), PSA_SUCCESS);

    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attr, 128);
    psa_set_key_usage_flags(&attr,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attr, alg);

    psa_key_id_t key_id = 0;
    zassert_equal(psa_import_key(&attr, key, sizeof(key), &key_id),
                  PSA_SUCCESS);

    uint8_t ct_tag[sizeof(pt) + 12] = {0};
    size_t ct_tag_len = 0;
    uint8_t dec[sizeof(pt)] = {0};
    size_t dec_len = 0;
    uint32_t before = mw320_psa_hw_op_count();

    zassert_equal(
        psa_aead_encrypt(key_id, alg, nonce, sizeof(nonce), aad, sizeof(aad),
                         pt, sizeof(pt), ct_tag, sizeof(ct_tag), &ct_tag_len),
        PSA_SUCCESS);
    zassert_equal(ct_tag_len, sizeof(pt) + 12U);

    zassert_equal(
        psa_aead_decrypt(key_id, alg, nonce, sizeof(nonce), aad, sizeof(aad),
                         ct_tag, ct_tag_len, dec, sizeof(dec), &dec_len),
        PSA_SUCCESS);
    zassert_equal(dec_len, sizeof(pt));
    zassert_mem_equal(dec, pt, sizeof(pt));
    zassert_equal(mw320_psa_hw_op_count(), before,
                  "12-byte CCM tag should have fallen back to software");

    psa_destroy_key(key_id);
}

ZTEST(mw320_crypto, test_psa_aes128_cbc_and_ctr_hw) {
    static const uint8_t key[16] = {0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae,
                                    0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88,
                                    0x09, 0xcf, 0x4f, 0x3c};
    static const uint8_t pt[32] = {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e,
        0x11, 0x73, 0x93, 0x17, 0x2a, 0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03,
        0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51};

    zassert_equal(psa_crypto_init(), PSA_SUCCESS);

    /* CBC-NO-PADDING roundtrip */
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attr, 128);
    psa_set_key_usage_flags(&attr,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attr, PSA_ALG_CBC_NO_PADDING);

    psa_key_id_t cbc_key = 0;
    zassert_equal(psa_import_key(&attr, key, sizeof(key), &cbc_key),
                  PSA_SUCCESS);

    uint8_t iv_ct[16 + sizeof(pt)] = {0};
    size_t iv_ct_len = 0;
    uint8_t dec[sizeof(pt)] = {0};
    size_t dec_len = 0;
    uint32_t before = mw320_psa_hw_op_count();

    zassert_equal(
        psa_cipher_encrypt(cbc_key, PSA_ALG_CBC_NO_PADDING, pt, sizeof(pt),
                           iv_ct, sizeof(iv_ct), &iv_ct_len),
        PSA_SUCCESS);
    zassert_equal(iv_ct_len, sizeof(iv_ct));
    zassert_equal(mw320_psa_hw_op_count(), before + 1U);

    zassert_equal(psa_cipher_decrypt(cbc_key, PSA_ALG_CBC_NO_PADDING, iv_ct,
                                     iv_ct_len, dec, sizeof(dec), &dec_len),
                  PSA_SUCCESS);
    zassert_equal(dec_len, sizeof(pt));
    zassert_equal(mw320_psa_hw_op_count(), before + 2U);
    zassert_mem_equal(dec, pt, sizeof(pt));
    psa_destroy_key(cbc_key);

    /* CTR (23 bytes: 1 full block + 7-byte tail) against NIST SP 800-38A F.5.1
     */
    static const uint8_t ctr_iv[16] = {0xf0, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5,
                                       0xf6, 0xf7, 0xf8, 0xf9, 0xfa, 0xfb,
                                       0xfc, 0xfd, 0xfe, 0xff};
    static const uint8_t expected_ctr[23] = {
        0x87, 0x4d, 0x61, 0x91, 0xb6, 0x20, 0xe3, 0x26, 0x1b, 0xef, 0x68, 0x64,
        0x99, 0x0d, 0xb6, 0xce, 0x98, 0x06, 0xf6, 0x6b, 0x79, 0x70, 0xfd};

    psa_set_key_algorithm(&attr, PSA_ALG_CTR);
    psa_key_id_t ctr_key = 0;
    zassert_equal(psa_import_key(&attr, key, sizeof(key), &ctr_key),
                  PSA_SUCCESS);

    uint8_t ctr_in[16 + 23];
    memcpy(ctr_in, ctr_iv, 16);
    memcpy(ctr_in + 16, expected_ctr, 23);
    memset(dec, 0, sizeof(dec));
    before = mw320_psa_hw_op_count();

    zassert_equal(
        psa_cipher_decrypt(ctr_key, PSA_ALG_CTR, ctr_in, sizeof(ctr_in), dec,
                           sizeof(dec), &dec_len),
        PSA_SUCCESS);
    zassert_equal(dec_len, 23U);
    zassert_equal(mw320_psa_hw_op_count(), before + 1U);
    zassert_mem_equal(dec, pt, 23U, "CTR tail mismatch");

    /* Also test psa_cipher_encrypt + decrypt roundtrip for 23 bytes */
    zassert_equal(psa_cipher_encrypt(ctr_key, PSA_ALG_CTR, pt, 23U, iv_ct,
                                     sizeof(iv_ct), &iv_ct_len),
                  PSA_SUCCESS);
    zassert_equal(iv_ct_len, 16U + 23U);
    zassert_equal(mw320_psa_hw_op_count(), before + 2U);

    memset(dec, 0, sizeof(dec));
    zassert_equal(psa_cipher_decrypt(ctr_key, PSA_ALG_CTR, iv_ct, iv_ct_len,
                                     dec, sizeof(dec), &dec_len),
                  PSA_SUCCESS);
    zassert_equal(dec_len, 23U);
    zassert_equal(mw320_psa_hw_op_count(), before + 3U);
    zassert_mem_equal(dec, pt, 23U);
    psa_destroy_key(ctr_key);
}

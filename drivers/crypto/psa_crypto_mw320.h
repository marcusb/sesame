#ifndef DRIVERS_CRYPTO_PSA_CRYPTO_MW320_H_
#define DRIVERS_CRYPTO_PSA_CRYPTO_MW320_H_

#include <psa/crypto_driver_common.h>

#ifdef __cplusplus
extern "C" {
#endif

psa_status_t mw320_psa_cipher_encrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* iv,
    size_t iv_length, const uint8_t* input, size_t input_length,
    uint8_t* output, size_t output_size, size_t* output_length);

psa_status_t mw320_psa_cipher_decrypt(const psa_key_attributes_t* attributes,
                                      const uint8_t* key_buffer,
                                      size_t key_buffer_size,
                                      psa_algorithm_t alg, const uint8_t* input,
                                      size_t input_length, uint8_t* output,
                                      size_t output_size,
                                      size_t* output_length);

psa_status_t mw320_psa_aead_encrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* nonce,
    size_t nonce_length, const uint8_t* additional_data,
    size_t additional_data_length, const uint8_t* plaintext,
    size_t plaintext_length, uint8_t* ciphertext, size_t ciphertext_size,
    size_t* ciphertext_length);

psa_status_t mw320_psa_aead_decrypt(
    const psa_key_attributes_t* attributes, const uint8_t* key_buffer,
    size_t key_buffer_size, psa_algorithm_t alg, const uint8_t* nonce,
    size_t nonce_length, const uint8_t* additional_data,
    size_t additional_data_length, const uint8_t* ciphertext,
    size_t ciphertext_length, uint8_t* plaintext, size_t plaintext_size,
    size_t* plaintext_length);

uint32_t mw320_psa_hw_op_count(void);

#ifdef __cplusplus
}
#endif

#endif /* DRIVERS_CRYPTO_PSA_CRYPTO_MW320_H_ */

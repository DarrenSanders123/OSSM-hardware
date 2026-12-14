#include <unity.h>

#include <cstring>

#include "broker_identity.h"

using namespace broker_identity;

void setUp() {}
void tearDown() {}

static void encode(const uint8_t (&bytes)[kSecretBytes], char (&out)[kSecretChars + 1]) {
    memset(out, 'x', sizeof out);
    encodeSecret(bytes, out);
}

void test_secret_is_base64url_without_padding() {
    uint8_t bytes[kSecretBytes];
    for (size_t i = 0; i < kSecretBytes; i++) bytes[i] = uint8_t(i);
    char out[kSecretChars + 1];
    encode(bytes, out);
    // Python: base64.urlsafe_b64encode(bytes(range(32))).rstrip(b"=")
    TEST_ASSERT_EQUAL_STRING("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8", out);
    TEST_ASSERT_TRUE(isSecret(out));
}

void test_secret_uses_the_url_safe_alphabet() {
    uint8_t ones[kSecretBytes];
    memset(ones, 0xff, sizeof ones);
    char out[kSecretChars + 1];
    encode(ones, out);
    TEST_ASSERT_EQUAL_STRING("__________________________________________8", out);

    uint8_t dashes[kSecretBytes];
    for (size_t i = 0; i < 30; i += 3) {
        dashes[i] = 0xfb;
        dashes[i + 1] = 0xef;
        dashes[i + 2] = 0xbe;
    }
    dashes[30] = 0xfb;
    dashes[31] = 0xff;
    encode(dashes, out);
    TEST_ASSERT_EQUAL_STRING("-----------------------------------------_8", out);
    TEST_ASSERT_TRUE(isSecret(out));
}

void test_secret_format_matches_the_dashboard() {
    // rad-app deviceSecretSchema: /^[A-Za-z0-9_-]{43}$/
    TEST_ASSERT_TRUE(isSecret("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8"));
    TEST_ASSERT_FALSE(isSecret("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh"));    // 42
    TEST_ASSERT_FALSE(isSecret("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8A"));  // 44
    TEST_ASSERT_FALSE(isSecret("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh="));   // padding
    TEST_ASSERT_FALSE(isSecret("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwd+h8"));   // base64, not url
    TEST_ASSERT_FALSE(isSecret(""));
    TEST_ASSERT_FALSE(isSecret(nullptr));
}

void test_login_name_is_ossm_and_a_lowercase_uuid() {
    TEST_ASSERT_TRUE(isLoginName("ossm-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f"));
    TEST_ASSERT_FALSE(isLoginName("ossm-3F2B8C1E-9D4A-4B6F-8E2C-1A2B3C4D5E6F"));  // uppercase
    TEST_ASSERT_FALSE(isLoginName("lkbx-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f"));  // Lockbox pool
    TEST_ASSERT_FALSE(isLoginName("ossm-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6"));   // short
    TEST_ASSERT_FALSE(isLoginName("ossm-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f0"));  // long
    TEST_ASSERT_FALSE(isLoginName("ossm-3f2b8c1e9d4a-4b6f-8e2c-1a2b3c4d5e6f-"));  // dash moved
    TEST_ASSERT_FALSE(isLoginName("ossm-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6g"));  // not hex
    TEST_ASSERT_FALSE(isLoginName("ossm/3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f"));  // topic level
    TEST_ASSERT_FALSE(isLoginName("ossm-"));
    TEST_ASSERT_FALSE(isLoginName(""));
    TEST_ASSERT_FALSE(isLoginName(nullptr));
}

void test_login_password_is_url_safe_and_bounded() {
    // The pool's passwords: 32 random bytes, base64url (43 characters).
    TEST_ASSERT_TRUE(isLoginPassword("AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8"));
    TEST_ASSERT_TRUE(isLoginPassword("0123456789abcdef"));  // shortest accepted
    TEST_ASSERT_FALSE(isLoginPassword("0123456789abcde"));
    char longest[kPasswordMaxChars + 2];
    memset(longest, 'a', sizeof longest);
    longest[kPasswordMaxChars] = '\0';
    TEST_ASSERT_TRUE(isLoginPassword(longest));
    longest[kPasswordMaxChars] = 'a';
    longest[kPasswordMaxChars + 1] = '\0';
    TEST_ASSERT_FALSE(isLoginPassword(longest));
    // A colon would break the one-key storage "<username>:<password>".
    TEST_ASSERT_FALSE(isLoginPassword("0123456789abcdef:"));
    TEST_ASSERT_FALSE(isLoginPassword("0123456789 abcdef"));
    TEST_ASSERT_FALSE(isLoginPassword(""));
    TEST_ASSERT_FALSE(isLoginPassword(nullptr));
}

void test_only_login_refusals_count() {
    TEST_ASSERT_TRUE(refusesLogin(4));   // bad user name or password
    TEST_ASSERT_TRUE(refusesLogin(5));   // not authorized
    TEST_ASSERT_FALSE(refusesLogin(0));  // accepted
    TEST_ASSERT_FALSE(refusesLogin(1));  // protocol
    TEST_ASSERT_FALSE(refusesLogin(2));  // client id
    TEST_ASSERT_FALSE(refusesLogin(3));  // server unavailable
}

void test_own_login_is_used_until_refused_three_times_in_a_row() {
    uint8_t refusals = 0;
    TEST_ASSERT_TRUE(useOwnLogin(true, refusals));
    refusals = refusalsAfter(refusals, true, false, 5);
    refusals = refusalsAfter(refusals, true, false, 4);
    TEST_ASSERT_EQUAL_UINT8(2, refusals);
    TEST_ASSERT_TRUE(useOwnLogin(true, refusals));
    refusals = refusalsAfter(refusals, true, false, 4);
    TEST_ASSERT_FALSE(useOwnLogin(true, refusals));
    // The build's login is in use now: its refusals and sessions change nothing.
    TEST_ASSERT_EQUAL_UINT8(refusals, refusalsAfter(refusals, false, false, 5));
    TEST_ASSERT_EQUAL_UINT8(refusals, refusalsAfter(refusals, false, true, 0));
    TEST_ASSERT_FALSE(useOwnLogin(true, refusals));
}

void test_a_session_with_the_own_login_clears_its_refusals() {
    uint8_t refusals = refusalsAfter(0, true, false, 5);
    refusals = refusalsAfter(refusals, true, false, 5);
    refusals = refusalsAfter(refusals, true, true, 0);
    TEST_ASSERT_EQUAL_UINT8(0, refusals);
    TEST_ASSERT_TRUE(useOwnLogin(true, refusals));
}

void test_other_failures_do_not_give_up_the_own_login() {
    // A broker that is down or a network that drops the connection says
    // nothing about the login.
    uint8_t refusals = 0;
    for (int i = 0; i < 10; i++) {
        refusals = refusalsAfter(refusals, true, false, 3);
        refusals = refusalsAfter(refusals, true, false, 0);
    }
    TEST_ASSERT_EQUAL_UINT8(0, refusals);
    TEST_ASSERT_TRUE(useOwnLogin(true, refusals));
}

void test_without_an_own_login_the_build_login_is_used() {
    TEST_ASSERT_FALSE(useOwnLogin(false, 0));
}

void test_refusals_saturate() {
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, refusalsAfter(UINT8_MAX, true, false, 5));
    TEST_ASSERT_FALSE(useOwnLogin(true, UINT8_MAX));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_secret_is_base64url_without_padding);
    RUN_TEST(test_secret_uses_the_url_safe_alphabet);
    RUN_TEST(test_secret_format_matches_the_dashboard);
    RUN_TEST(test_login_name_is_ossm_and_a_lowercase_uuid);
    RUN_TEST(test_login_password_is_url_safe_and_bounded);
    RUN_TEST(test_only_login_refusals_count);
    RUN_TEST(test_own_login_is_used_until_refused_three_times_in_a_row);
    RUN_TEST(test_a_session_with_the_own_login_clears_its_refusals);
    RUN_TEST(test_other_failures_do_not_give_up_the_own_login);
    RUN_TEST(test_without_an_own_login_the_build_login_is_used);
    RUN_TEST(test_refusals_saturate);
    return UNITY_END();
}

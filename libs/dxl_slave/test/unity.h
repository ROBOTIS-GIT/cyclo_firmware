/**
 * @file unity.h
 * @brief Minimal Unity-style test framework
 * 
 * A lightweight test framework for embedded C testing.
 * Based on the Unity Test Framework concept but simplified.
 */

#ifndef UNITY_H
#define UNITY_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* Test Framework State                                                       */
/*============================================================================*/

typedef struct {
    int tests_run;
    int tests_passed;
    int tests_failed;
    const char *current_test_name;
    const char *current_file;
    int current_line;
    bool test_failed;
} unity_state_t;

extern unity_state_t Unity;

/*============================================================================*/
/* Test Framework Functions                                                   */
/*============================================================================*/

static inline void UnityBegin(const char *filename) {
    Unity.tests_run = 0;
    Unity.tests_passed = 0;
    Unity.tests_failed = 0;
    Unity.current_file = filename;
    Unity.test_failed = false;
    printf("\n--- Running tests from %s ---\n\n", filename);
}

static inline int UnityEnd(void) {
    printf("\n--- Test Summary ---\n");
    printf("Tests Run: %d\n", Unity.tests_run);
    printf("Tests Passed: %d\n", Unity.tests_passed);
    printf("Tests Failed: %d\n", Unity.tests_failed);
    printf("-------------------\n\n");
    return Unity.tests_failed;
}

/* Forward declarations for setUp/tearDown */
extern void setUp(void);
extern void tearDown(void);

static inline void UnityDefaultTestRun(void (*test_func)(void), const char *test_name) {
    Unity.current_test_name = test_name;
    Unity.test_failed = false;
    Unity.tests_run++;
    
    printf("Running %s... ", test_name);
    fflush(stdout);
    
    /* Call setUp before test */
    setUp();
    
    test_func();
    
    /* Call tearDown after test */
    tearDown();
    
    if (!Unity.test_failed) {
        Unity.tests_passed++;
        printf("PASSED\n");
    } else {
        Unity.tests_failed++;
    }
}

/*============================================================================*/
/* Assertion Macros                                                           */
/*============================================================================*/

#define TEST_FAIL_MESSAGE(message) do { \
    printf("FAILED\n"); \
    printf("  %s:%d: %s\n", __FILE__, __LINE__, message); \
    Unity.test_failed = true; \
} while(0)

#define TEST_ASSERT(condition) do { \
    if (!(condition)) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Assertion failed: %s\n", __FILE__, __LINE__, #condition); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_TRUE(condition) TEST_ASSERT(condition)
#define TEST_ASSERT_FALSE(condition) TEST_ASSERT(!(condition))
#define TEST_ASSERT_NULL(pointer) TEST_ASSERT((pointer) == NULL)
#define TEST_ASSERT_NOT_NULL(pointer) TEST_ASSERT((pointer) != NULL)

#define TEST_ASSERT_EQUAL(expected, actual) do { \
    if ((expected) != (actual)) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected %ld, got %ld\n", __FILE__, __LINE__, \
               (long)(expected), (long)(actual)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_EQUAL_INT(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_INT8(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_INT16(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_INT32(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_UINT(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_UINT8(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_UINT16(expected, actual) TEST_ASSERT_EQUAL(expected, actual)
#define TEST_ASSERT_EQUAL_UINT32(expected, actual) TEST_ASSERT_EQUAL(expected, actual)

#define TEST_ASSERT_NOT_EQUAL(expected, actual) do { \
    if ((expected) == (actual)) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected NOT %ld, got %ld\n", __FILE__, __LINE__, \
               (long)(expected), (long)(actual)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_EQUAL_HEX(expected, actual) do { \
    if ((expected) != (actual)) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected 0x%lX, got 0x%lX\n", __FILE__, __LINE__, \
               (unsigned long)(expected), (unsigned long)(actual)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_EQUAL_HEX8(expected, actual) TEST_ASSERT_EQUAL_HEX(expected, actual)
#define TEST_ASSERT_EQUAL_HEX16(expected, actual) TEST_ASSERT_EQUAL_HEX(expected, actual)
#define TEST_ASSERT_EQUAL_HEX32(expected, actual) TEST_ASSERT_EQUAL_HEX(expected, actual)

#define TEST_ASSERT_EQUAL_MEMORY(expected, actual, len) do { \
    if (memcmp((expected), (actual), (len)) != 0) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Memory comparison failed (length %d)\n", \
               __FILE__, __LINE__, (int)(len)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_EQUAL_STRING(expected, actual) do { \
    if (strcmp((expected), (actual)) != 0) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected \"%s\", got \"%s\"\n", \
               __FILE__, __LINE__, (expected), (actual)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_GREATER_THAN(threshold, actual) do { \
    if (!((actual) > (threshold))) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected %ld > %ld\n", __FILE__, __LINE__, \
               (long)(actual), (long)(threshold)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

#define TEST_ASSERT_LESS_THAN(threshold, actual) do { \
    if (!((actual) < (threshold))) { \
        printf("FAILED\n"); \
        printf("  %s:%d: Expected %ld < %ld\n", __FILE__, __LINE__, \
               (long)(actual), (long)(threshold)); \
        Unity.test_failed = true; \
        return; \
    } \
} while(0)

/*============================================================================*/
/* Test Runner Macros                                                         */
/*============================================================================*/

#define RUN_TEST(test_func) UnityDefaultTestRun(test_func, #test_func)

#define UNITY_BEGIN() UnityBegin(__FILE__)
#define UNITY_END() UnityEnd()

/*============================================================================*/
/* Test Setup/Teardown                                                        */
/*============================================================================*/

/* These must be defined by the test file */
/* Declared above as extern */

#ifdef __cplusplus
}
#endif

#endif /* UNITY_H */

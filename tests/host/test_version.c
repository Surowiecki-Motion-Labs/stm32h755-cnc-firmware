#include "test_util.h"
#include "version.h"

#include <string.h>

static void version_macros_are_consistent(void)
{
    CHECK_EQ(FW_VERSION_MAJOR, 1);
    CHECK_EQ(FW_VERSION_MINOR, 6);
    CHECK_EQ(FW_VERSION_PATCH, 2);
    CHECK(strcmp(FW_VERSION_STRING, "1.6.2") == 0);
}

int main(void)
{
    RUN_TEST(version_macros_are_consistent);

    return test_summary("version");
}

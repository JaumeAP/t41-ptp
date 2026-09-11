#include <cstdio>

int checksRun = 0;
int failures = 0;

void runPtpBaseTests();
void runTransportTests();
void runServoTests();
void runAes67InteropTests();

int main()
{
    runPtpBaseTests();
    runTransportTests();
    runServoTests();
    runAes67InteropTests();

    std::printf("%d checks, %d failures\n", checksRun, failures);
    return failures == 0 ? 0 : 1;
}

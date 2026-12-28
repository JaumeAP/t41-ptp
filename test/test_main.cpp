#include <cstdio>

int checksRun = 0;
int failures = 0;

void runPtpBaseTests();
void runForeignMasterTests();
void runTransportTests();
void runServoTests();
void runAes67InteropTests();
void runLwipT41Tests();

int main()
{
    runPtpBaseTests();
    runForeignMasterTests();
    runTransportTests();
    runServoTests();
    runAes67InteropTests();
    runLwipT41Tests();

    std::printf("%d checks, %d failures\n", checksRun, failures);
    return failures == 0 ? 0 : 1;
}

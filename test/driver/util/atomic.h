#pragma once

// Nothing interrupts the host: a test calls enet_isr() itself, when it wants.
#define ATOMIC_RESTORESTATE
#define ATOMIC_BLOCK(type) for (int once_ = 1; once_ != 0; once_ = 0)

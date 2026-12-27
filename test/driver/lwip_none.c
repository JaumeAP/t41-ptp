// What lwip_t41.c asks of lwIP on paths the host tests never take. The linker
// wants the names; a call to any of them is a mistake in a test.
//
// No lwIP header here, so the names are all there is to keep up to date.

#include <stdlib.h>

#define NEVER_CALLED(name) void name(void) { abort(); }

NEVER_CALLED(ethernet_input)
NEVER_CALLED(etharp_output)
NEVER_CALLED(lwip_init)
NEVER_CALLED(netif_add)
NEVER_CALLED(netif_add_ext_callback)
NEVER_CALLED(netif_remove)
NEVER_CALLED(netif_remove_ext_callback)
NEVER_CALLED(netif_set_addr)
NEVER_CALLED(netif_set_default)
NEVER_CALLED(netif_set_link_down)
NEVER_CALLED(netif_set_link_up)
NEVER_CALLED(pbuf_alloc)
NEVER_CALLED(pbuf_copy_partial)
NEVER_CALLED(pbuf_free)
NEVER_CALLED(pbuf_take)
NEVER_CALLED(sys_check_timeouts)

const unsigned int ip_addr_any = 0;

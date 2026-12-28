#pragma once

#include <ctime>  // before errqueue.h, which uses timespec

#include <linux/errqueue.h>
#include <sys/socket.h>

// Where a message holds the timestamps the kernel has given it, or a null
// pointer. They are an scm_timestamping, and the software one is the first.
inline unsigned char *timestampsIn(msghdr &msg)
{
    for (cmsghdr *c = CMSG_FIRSTHDR(&msg); c != nullptr; c = CMSG_NXTHDR(&msg, c))
    {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPING)
        {
            return CMSG_DATA(c);
        }
    }
    return nullptr;
}

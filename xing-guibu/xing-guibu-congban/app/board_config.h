#pragma once

#if defined(BOARD_IS_MAIN) == defined(BOARD_IS_SLAVE)
#error "Define exactly one of BOARD_IS_MAIN / BOARD_IS_SLAVE"
#endif

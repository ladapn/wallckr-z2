/* The section BT_CONN_CB_DEFINE puts connection callbacks in; with
 * CONFIG_BT_CONN, common-rom-bt.ld adds it.
 */
#include <zephyr/linker/iterable_sections.h>

ITERABLE_SECTION_ROM(bt_conn_cb, Z_LINK_ITERABLE_SUBALIGN)

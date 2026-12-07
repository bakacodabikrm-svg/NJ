#ifndef COURSE_UPPER_PICK_H
#define COURSE_UPPER_PICK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Camera-side X drives on CAN2. All APIs are called in the foreground. */
bool upper_pick_init(void);
bool upper_pick_start(uint8_t fruit_mark, uint16_t extension_tenth_mm, uint32_t now_ms);
bool upper_pick_start_row(uint8_t fruit_mark, uint16_t extension_tenth_mm, uint32_t now_ms);
bool upper_pick_start_row_at(uint8_t mark,uint16_t extension_tenth_mm,uint16_t lift_deg,uint32_t now_ms);
bool upper_pick_start_rolling(uint8_t mark,uint16_t extension_tenth_mm,uint16_t lift_deg,uint32_t now_ms);
bool upper_pick_clear_to_cruise(void);
/* Explicit stationary departure request. Only a failed read-only stow exchange can
 * be rearmed. A fresh five-register stow check must still pass before any pick. */
bool upper_pick_rearm_stow(void);
bool upper_pick_check_stowed(uint32_t now_ms);
bool upper_pick_inspect_stow(uint32_t now_ms);
bool upper_pick_inspect_axis(uint8_t node,uint32_t now_ms);
void upper_pick_axis_report(char *out,size_t capacity);
void upper_pick_stow_report(char *out,size_t capacity);
bool upper_pick_stowed(void);
bool upper_pick_empty(void);
void upper_pick_step(uint32_t now_ms, bool base_stopped);
bool upper_pick_take_step(char *out,size_t capacity,uint32_t run,uint32_t token);
void upper_pick_abort(void);
bool upper_pick_busy(void);
bool upper_pick_fault(void);
void upper_pick_voltage_fault(uint8_t *id,uint16_t *mv);
const char *upper_pick_phase(void);

#endif

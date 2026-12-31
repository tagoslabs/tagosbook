/* Generated from board CSVs by generate.py; do not edit. */
#ifndef KEYMAP_H
#define KEYMAP_H
#define COLUMN_COUNT 18U
#define ROW_COUNT 8U
#define KEY_COUNT 105U
#define PRESSED_CAPACITY 16U
typedef struct { GPIO_TypeDef *port; uint8_t pin; } Pin;
typedef struct { uint8_t column; uint8_t row; } KeyPair;
static const Pin columns[COLUMN_COUNT] = {
    {GPIOA, 0U}, /* J1.3 PA0 */
    {GPIOA, 1U}, /* J1.4 PA1 */
    {GPIOA, 2U}, /* J1.13 PA2 */
    {GPIOA, 3U}, /* J1.14 PA3 */
    {GPIOA, 4U}, /* J1.15 PA4 */
    {GPIOA, 5U}, /* J1.16 PA5 */
    {GPIOA, 6U}, /* J1.17 PA6 */
    {GPIOA, 7U}, /* J1.18 PA7 */
    {GPIOC, 0U}, /* J1.19 PC0 */
    {GPIOC, 1U}, /* J1.20 PC1 */
    {GPIOC, 2U}, /* J1.21 PC2 */
    {GPIOC, 3U}, /* J1.22 PC3 */
    {GPIOC, 4U}, /* J1.23 PC4 */
    {GPIOC, 5U}, /* J1.24 PC5 */
    {GPIOB, 0U}, /* J1.26 PB0 */
    {GPIOB, 1U}, /* J1.27 PB1 */
    {GPIOB, 2U}, /* J1.30 PB2 */
    {GPIOB, 10U}, /* J1.33 PB10 */
};
static const Pin rows[ROW_COUNT] = {
    {GPIOB, 11U}, /* J1.25 PB11 */
    {GPIOB, 12U}, /* J1.28 PB12 */
    {GPIOB, 13U}, /* J1.29 PB13 */
    {GPIOB, 14U}, /* J1.31 PB14 */
    {GPIOB, 15U}, /* J1.32 PB15 */
    {GPIOD, 0U}, /* J1.34 PD0 */
    {GPIOD, 1U}, /* J1.35 PD1 */
    {GPIOD, 2U}, /* J1.36 PD2 */
};
static const KeyPair keypairs[KEY_COUNT] = {
    {16U, 0U}, /* 0: Esc */
    {13U, 1U}, /* 1: F1 */
    {14U, 1U}, /* 2: F2 */
    {14U, 7U}, /* 3: F3 */
    {14U, 0U}, /* 4: F4 */
    {3U, 0U}, /* 5: F5 */
    {9U, 0U}, /* 6: F6 */
    {11U, 7U}, /* 7: F7 */
    {11U, 1U}, /* 8: F8 */
    {3U, 1U}, /* 9: F9 */
    {3U, 3U}, /* 10: F10 */
    {4U, 3U}, /* 11: F11 */
    {6U, 3U}, /* 12: F12 */
    {16U, 1U}, /* 13: Tilde */
    {16U, 3U}, /* 14: 1 */
    {13U, 3U}, /* 15: 2 */
    {14U, 3U}, /* 16: 3 */
    {12U, 3U}, /* 17: 4 */
    {12U, 1U}, /* 18: 5 */
    {15U, 1U}, /* 19: 6 */
    {15U, 3U}, /* 20: 7 */
    {9U, 3U}, /* 21: 8 */
    {11U, 3U}, /* 22: 9 */
    {10U, 3U}, /* 23: 0 */
    {10U, 1U}, /* 24: Minus */
    {9U, 1U}, /* 25: Equal */
    {3U, 7U}, /* 26: Backspace */
    {16U, 7U}, /* 27: Tab */
    {16U, 2U}, /* 28: Q */
    {13U, 2U}, /* 29: W */
    {14U, 2U}, /* 30: E */
    {12U, 2U}, /* 31: R */
    {12U, 7U}, /* 32: T */
    {15U, 7U}, /* 33: Y */
    {15U, 2U}, /* 34: U */
    {9U, 2U}, /* 35: I */
    {11U, 2U}, /* 36: O */
    {10U, 2U}, /* 37: P */
    {10U, 7U}, /* 38: LeftBracket */
    {9U, 7U}, /* 39: RightBracket */
    {3U, 4U}, /* 40: Backslash */
    {13U, 7U}, /* 41: CapsLock */
    {16U, 4U}, /* 42: A */
    {13U, 4U}, /* 43: S */
    {14U, 4U}, /* 44: D */
    {12U, 4U}, /* 45: F */
    {12U, 0U}, /* 46: G */
    {15U, 0U}, /* 47: H */
    {15U, 4U}, /* 48: J */
    {9U, 4U}, /* 49: K */
    {11U, 4U}, /* 50: L */
    {10U, 4U}, /* 51: Semicolon */
    {10U, 0U}, /* 52: Quote */
    {3U, 5U}, /* 53: Enter */
    {17U, 7U}, /* 54: LeftShift */
    {16U, 5U}, /* 55: Z */
    {13U, 5U}, /* 56: X */
    {14U, 5U}, /* 57: C */
    {12U, 5U}, /* 58: V */
    {12U, 6U}, /* 59: B */
    {15U, 6U}, /* 60: N */
    {15U, 5U}, /* 61: M */
    {9U, 5U}, /* 62: Comma */
    {11U, 5U}, /* 63: Period */
    {10U, 6U}, /* 64: Slash */
    {17U, 5U}, /* 65: RightShift */
    {8U, 1U}, /* 66: Fn (swapped: was LeftCtrl) */
    {255U, 0U}, /* 67: LeftCtrl (swapped: corner key, was Fn) */
    {6U, 7U}, /* 68: Windows */
    {7U, 0U}, /* 69: LeftAlt */
    {3U, 6U}, /* 70: Space */
    {7U, 6U}, /* 71: RightAlt */
    {8U, 5U}, /* 72: RightCtrl */
    {5U, 6U}, /* 73: Left */
    {4U, 6U}, /* 74: Down */
    {5U, 0U}, /* 75: Up */
    {6U, 6U}, /* 76: Right */
    {6U, 1U}, /* 77: Insert */
    {4U, 1U}, /* 78: Delete */
    {5U, 1U}, /* 79: Home */
    {5U, 3U}, /* 80: End */
    {2U, 1U}, /* 81: PageUp */
    {2U, 3U}, /* 82: PageDown */
    {1U, 0U}, /* 83: NumLock */
    {1U, 7U}, /* 84: NumpadSlash */
    {1U, 2U}, /* 85: NumpadAsterisk */
    {1U, 1U}, /* 86: NumpadMinus */
    {1U, 4U}, /* 87: Numpad7 */
    {1U, 3U}, /* 88: Numpad8 */
    {1U, 5U}, /* 89: Numpad9 */
    {1U, 6U}, /* 90: NumpadPlus */
    {0U, 0U}, /* 91: Numpad4 */
    {0U, 7U}, /* 92: Numpad5 */
    {0U, 2U}, /* 93: Numpad6 */
    {0U, 1U}, /* 94: Numpad1 */
    {0U, 4U}, /* 95: Numpad2 */
    {0U, 3U}, /* 96: Numpad3 */
    {0U, 6U}, /* 97: Numpad0 */
    {6U, 2U}, /* 98: NumpadDot */
    {0U, 5U}, /* 99: NumpadEnter */
    {7U, 3U}, /* 100: Copilot */
    {5U, 7U}, /* 101: Numpad '=' (Fn: Calculator) */
    {5U, 2U}, /* 102: NumpadOpenParen */
    {2U, 7U}, /* 103: NumpadCloseParen */
    {2U, 2U}, /* 104: NumpadMoonBackspace (Fn: Sleep) */
};
#endif

# Source notices

The application and motor-control firmware in this project were based on the
[STM32 FOC firmware in Skythinker616/foc-wheel-legged-robot](https://github.com/Skythinker616/foc-wheel-legged-robot/tree/master/stm32-foc),
distributed upstream with the GNU General Public License, version 3. See
[LICENSE](LICENSE) for the upstream license text. The board design is documented
in the [SimpleFOC103 hardware project](https://oshwhub.com/skythinker/simplefoc103).

The f103_demo version was modified on 2026-11-27 to revise motor shutdown,
calibration, encoder diagnostics, CAN feedback and settings persistence.
STM32 HAL and CMSIS files carry their own notices in the relevant source files.

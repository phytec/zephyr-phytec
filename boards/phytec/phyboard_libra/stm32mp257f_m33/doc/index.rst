.. zephyr:board:: phyboard_libra

phyBOARD-Libra STM32MP257F
##########################

Overview
********

The phyBOARD-Libra is a development board (carrier board) for the PHYTEC
phyFLEX-STM32MP2x FPSC System on Module (SoM) family. This page describes the
board used with the phyFLEX-STM32MP257F SoM, which is built around the
STMicroelectronics STM32MP257F processor. The processor contains a dual-core
Cortex-A35 cluster, a Cortex-M33 core and a Cortex-M0+ core.

Zephyr is ported to run on the Cortex-M33 core, while Linux (Yocto-based
OpenSTLinux) runs on the Cortex-A35 cluster.

.. image:: img/phyboard_libra_stm32mp257f.jpg
   :align: center
   :alt: phyBOARD-Libra with the phyFLEX-STM32MP257F SoM
   :width: 500

More information about the board can be found at the
`PHYTEC website`_.

Hardware
********

The features below are those of the phyBOARD-Libra with the
phyFLEX-STM32MP257F SoM. They may differ with another SoM.

- SoC: STM32MP257F

  - 2x Cortex-A35 at 1.5 GHz
  - 1x Cortex-M33 at 400 MHz
  - 1x Cortex-M0+ at 200 MHz

- RAM: 2 GB LPDDR4 (SoM)
- Storage:

  - 8 GB eMMC (SoM)
  - 64 MB SPI NOR flash (board)
  - microSD card slot (board)
  - 4 kB EEPROM (SoM), 256 kB EEPROM (board)

- Ethernet: 2x 10/100/1000BASE-T (TSN and AVB)
- USB: 1x USB 2.0 host, 1x USB 2.0 dual-role
- Serial: 1x RS-232 or RS-485
- CAN: 3x CAN FD
- I²C: 4x
- SPI: 1x
- PWM: 2x
- Audio: 1x SAI
- PCIe: 1x M.2 Key-E connector (Gen2, 1 lane)
- Display: 2x LVDS and 1x MIPI DSI
- Camera: 1x MIPI CSI-2
- ADC: up to 13x, 12-bit
- Debug: JTAG header, FTDI USB UART

Supported Features
==================

.. zephyr:board-supported-hw::

Connections and IOs
===================

UART
----

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Board Name
     - SoM Name
     - Usage
   * - USB Debug (M33)
     - UART4
     - Zephyr console of the Cortex-M33, via USB
   * - USB Debug (A35)
     - UART3
     - Linux console of the Cortex-A35, via USB

.. note::
   Interfaces used by Zephyr on the Cortex-M33 must not be used by Linux at the
   same time. See the section "Disabling Interfaces in Linux" below.

System Clock
============

The Cortex-M33 core runs at 400 MHz.

Programming and Debugging
*************************

Building an application
=======================

As an example, one can build the :zephyr:code-sample:`synchronization` sample:

.. zephyr-app-commands::
   :zephyr-app: samples/synchronization
   :host-os: unix
   :board: phyboard_libra/stm32mp257fxx/m33
   :goals: build

Starting the Cortex-M33 via remoteproc
======================================

Copy ``zephyr.elf`` to ``/lib/firmware`` on the target. Then find the
remoteproc instance of the Cortex-M33, load the firmware and start it:

.. code-block:: console

   target$ cat /sys/class/remoteproc/remoteproc*/name
   target$ echo zephyr.elf > /sys/class/remoteproc/remoteprocX/firmware
   target$ echo start > /sys/class/remoteproc/remoteprocX/state

Replace ``X`` with the number of the remoteproc instance of the Cortex-M33.
The output of Zephyr is available on UART4.

.. warning::
   Remoteproc only reads firmware files from the ``/lib/firmware`` directory.

Disabling Interfaces in Linux
=============================

If Zephyr uses a peripheral on the Cortex-M33 while Linux runs on the
Cortex-A35 cluster, disable that peripheral in the Linux devicetree to avoid
conflicts.

PHYTEC provides the devicetree overlay
``stm32mp2-phyflex-libra-rdk-m33-examples.dtso`` for the examples running on the
Cortex-M33. It disables in Linux the interfaces used by these examples.

.. _PHYTEC website:
   https://www.phytec.eu/en/produkte/development-kits/phyflex-stm32mp2x-fpsc-kit/
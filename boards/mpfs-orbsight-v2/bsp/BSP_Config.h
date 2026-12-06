/** ----------------------------------------------------------------------------
 * @file        BSP_Config.h
 * @brief       BSP configuration, shared by the application
 *              (src/application/bsp/) and the HSS (boards/mpfs-orbsight-v2/
 *              bsp/). The two copies of this file must stay byte-identical;
 *              the HSS view is selected with BSP_HSS_BUILD (see below).
 * @author      Trajce Nikolov | nick@rfim.co.uk
 *              Koksal Kurt    | koksal.kurt@outlook.com
 * @date        January 2026 - February 2026
 *
 * @version     1.4.0       /// One file for the application and the HSS
 *                          /// (merged with the HSS-side subset):
 *                          /// BSP_HSS_BUILD selects the HSS view, with the
 *                          /// Bootloader log location from HSS menuconfig
 *                          /// and application-only settings hidden
 *                          /// Removed project-only macros so the file holds
 *                          /// BSP configuration only:
 *                          /// BSP_NAND_TEST_* and BSP_SCRUB_MSS_DDR_* moved
 *                          /// to bsp_unit_tests/bsp_unit_test_config.h,
 *                          /// BSP_DDR_READ_WRITE_SW_IMAGE moved to
 *                          /// bsp_utils/config.h
 *                          /// Added BOOT_LOG_NAND_BASE_ADDR and
 *                          /// BOOT_LOG_NAND_SIZE (NAND Bootloader log ring
 *                          /// location and size, set by HSS menuconfig)
 *                          /// BOOT_PARAMS_NAND and BSP_SCRUB_NAND_AVAILABLE
 *                          /// enabled on the BSP_Nand_Flash driver; NAND
 *                          /// scrub geometry set to the device; added the
 *                          /// NAND Flash section (DMA buffer address)
 *                          /// Removed BSP_MAX_NUM_OBSERVERS and
 *                          /// BSP_TVS_MONITORED_VOLTAGE_* (HK event engine
 *                          /// removed with BSP_HK.c)
 * @version     1.3.0       /// HDR coeff and ADC offset ranges -> [0 - 65535]
 *                          /// Added camera acquisition default parameter
 *                          /// values (BSP_CAMERA_DEFAULT_*)
 *                          /// Added PAC1934 shunt resistor macro
 *                          /// Updated Camera parameters ranges
 *                          /// Remove Usage Related macros from BSP Config.h
 * @version     1.2.3       /// Update Exposure time and adc offset ranges
 * @version     1.2.0       /// Got rid of ethernet link setup macros
 *                          /// Managed now by config functions as per updated
 *                          /// ICD
 *                          /// Added BSP_MAX_NUM_OBSERVERS
 *                          /// Added switch for computing images checksum
 *                          /// Added various min/max ranges
 *                          /// CHanged the ACQ DMA timeout macro
 * @version     1.0.5       /// Moved the VERSION macros into separate file
 *                          /// Added link speed macro
 * @version     1.0.4       /// Increased patch version
 *                          /// Moved out UNIT_TEST macros
 * @version     1.0.3       /// Added CONST and TWEAKABLE macro types
 * @version     1.0.2       /// Increased the patch version
 *                          /// Added macro for setting the link speed as
 *                          /// 1Gps w jumbo frames on
 * @version     1.0.1       /// Increased the patch version
 * @version     1.0.0
 *
 * @copyright   RFIM Space 2025-2026
 * -----------------------------------------------------------------------------
*/

#ifndef BSP_CONFIG_H_
#define BSP_CONFIG_H_

/** ----------------------------------------------------------------------------
 * @brief Build selection: application or HSS.
 *
 * The HSS build defines BSP_HSS_BUILD on the compiler command line
 * (boards/mpfs-orbsight-v2/Makefile); the application build does not. In
 * the HSS build this file:
 *   - includes the HSS menuconfig settings (config.h), from which the
 *     Bootloader log location is taken (BOOT_LOG_NAND_BASE_ADDR /
 *     BOOT_LOG_NAND_SIZE)
 *   - hides the blocks marked "Application only", so the HSS sees only the
 *     macros used by the shared Bootloader 0 modules (BSP_Boot_Params,
 *     BSP_Boot_Loader0, BSP_Flash, BSP_Nand_Flash)
 *
 * The settings outside the "Application only" blocks are used by both
 * images, which read and write the same Flash structures: build the
 * application and the HSS from the same revision of this file.
 *
 * @note CONST macro, defined by the HSS build only
 * -----------------------------------------------------------------------------
*/
#ifdef BSP_HSS_BUILD
#include "config.h"     /* HSS menuconfig (Kconfig) settings              */
#endif

/** ----------------------------------------------------------------------------
 * @NOTE: Macros are split into two types:
 *  CONST       The user must not change at any circumstance, they are given
 *              as they are and should remain intact
 *  TWEAKABLE   The user is free to modify as per needs
 */

#ifndef BSP_HSS_BUILD   /* Application only ------------------------------ */

/** ----------------------------------------------------------------------------
 * @brief Global toggle for UART diagnostic messaging.
 *
 * When this macro is defined, the system enables a suite of verbose debug
 * strings directed to the UART console. It allows for real-time monitoring
 * of application flow, hardware initialization status, and error states.
 *
 * @note Undefining this macro in production builds reduces the binary size
 * and eliminates UART transmission overhead.
 *
 * @note TWEAKABLE macro
 * -----------------------------------------------------------------------------
*/
#define DEBUG_PRINT



/** ----------------------------------------------------------------------------
 * @brief Length of the static buffer used for non-stdlib snprintf custom
 *          implementation
 *
 * @note Used only for DEBUG outpot on UART purpose. Not meant for flight code
 *
 * @note TWEAKABLE macro
 * -----------------------------------------------------------------------------
*/
#define DEBUG_PRINT_BUF_LEN             (512u)

/** ----------------------------------------------------------------------------
 * @brief Enables intentional ECC error injection for memory testing.
 *
 * When defined, this macro activates diagnostic code paths that deliberately
 * corrupt data or parity bits during memory writes. This is used to verify
 * that the hardware's Error Correction Code (ECC) logic correctly detects
 * (and, if applicable, corrects) memory faults.
 *
 * @warning This should never be enabled in production builds as it
 * intentionally compromises data integrity.
 *
 * @note TWEAKABLE macro
 * -----------------------------------------------------------------------------
*/
/// #define TEST_INJECT_ECC_ERRORS

#endif  /* !BSP_HSS_BUILD: Application only */

/** ----------------------------------------------------------------------------
 * @brief Selects the storage backend for Bootloader 0 persistent data
 * (Bootloader log ring and Boot Parameters).
 *
 * When defined, BSP_Boot_Loader0.c and BSP_Boot_Params.c store their data
 * on NAND Flash through the BSP_Nand_Flash API. When undefined,
 * the data is kept in the reserved top region of the golden SW QSPI NOR
 * Flash (MSS QSPI @ 0x21000000: log ring @ 0x01FD0000, Boot Parameters
 * sector @ 0x01FF0000).
 *
 * NAND layout (1 MB erase blocks, one record per 8 KB page, programmed with
 * BSP_nand_program() so appends never erase earlier records):
 *   - Bootloader log ring  blocks 4093-4094  0xFFD00000 - 0xFFEFFFFF
 *                          (default; see BOOT_LOG_NAND_BASE_ADDR below)
 *   - Boot Parameters      block  4095       0xFFF00000 - 0xFFFFFFFF
 *
 * @warning Used by both the application and the HSS, and the two must
 * agree: the application writes the store the HSS reads.
 *
 * @note TWEAKABLE macro
 * -----------------------------------------------------------------------------
*/
#define BOOT_PARAMS_NAND

/** ----------------------------------------------------------------------------
 * @brief Location and size of the Bootloader log ring on NAND Flash
 * (BOOT_PARAMS_NAND backend; the QSPI NOR backend keeps its fixed region).
 *
 * BOOT_LOG_NAND_BASE_ADDR is the byte address of the first ring block and
 * BOOT_LOG_NAND_SIZE the ring size in bytes. BSP_Boot_Loader0.c checks at
 * build time that both are whole NAND erase blocks, that the ring has at
 * least 2 blocks and lies in the first 4 GB; BSP_Boot_Params.c checks that
 * it does not overlap the Boot Parameters block (block 4095, 0xFFF00000).
 *
 * The HSS writes this log from its boot events and the application reads
 * it. In the HSS build the values come from menuconfig (Services > Boot
 * Service > Boot Parameters > Write boot events to the Flash boot log:
 * CONFIG_BOOT_PARAMS_LOG_NAND_BASE_ADDR / CONFIG_BOOT_PARAMS_LOG_NAND_SIZE).
 * The application build - and an HSS build with the boot log disabled, or
 * whose config.h predates the options - uses the defaults below: blocks
 * 4093-4094, directly below the Boot Parameters block.
 *
 * @warning The application build does not see the HSS menuconfig. If the
 * HSS moves the log away from the defaults, change the defaults below to
 * match, or the application reads the wrong blocks.
 *
 * @note TWEAKABLE macros, set from menuconfig in the HSS build
 * -----------------------------------------------------------------------------
*/
#ifdef CONFIG_BOOT_PARAMS_LOG_NAND_BASE_ADDR
#define BOOT_LOG_NAND_BASE_ADDR             ((uint32_t)CONFIG_BOOT_PARAMS_LOG_NAND_BASE_ADDR)
#else
#define BOOT_LOG_NAND_BASE_ADDR             (0xFFD00000u)
#endif

#ifdef CONFIG_BOOT_PARAMS_LOG_NAND_SIZE
#define BOOT_LOG_NAND_SIZE                  ((uint32_t)CONFIG_BOOT_PARAMS_LOG_NAND_SIZE)
#else
#define BOOT_LOG_NAND_SIZE                  (0x00200000u)   /// 2 MB, 2 blocks
#endif

/** ----------------------------------------------------------------------------
 * @name MSS eMMC Software Update  Configuration
 * @{
 */

/** * @brief Starting sector number for eMMC read/write operations.
 * Defines the logical block address (LBA) where the data transfer begins.
 *
 * For Yocto Linux Image | payload      0u
 * For HSS Payload with Yocto GPT       139264u
 *
 * @note TWAKABLE macro
 */
/// #define MSS_EMMC_SECTOR_NUMBER      (139264u)
#define MSS_EMMC_SECTOR_NUMBER          (0u)

/**
 * @brief Standard hardware block size for the eMMC device.
 * Fixed at 512 bytes per the eMMC specification.
 *
 * @note CONST macro
 */
#define MSS_EMMC_BLOCK_SIZE              (512u)

#ifndef BSP_HSS_BUILD   /* Application only ------------------------------ */

/**
 * @brief Total size of the data buffer in bytes.
 * @note This must be a multiple of the block size (512 bytes).
 * For this configuration, it represents 8 blocks (4096 / 512).
 *
 * @note CONST macro
 */
#define MSS_EMMC_BUFFER_SIZE             (4096u)

/**
 * @brief SDMA (Single Operation Direct Memory Access) Enable flag.
 * Set to 1u to enable, 0u to disable. Currently disabled in favor of ADMA2.
 *
 * @note TWEAKABLE macro mutually exclusive with MSS_EMMC_USE_ADMA2
 */
#define MSS_EMMC_USE_SDMA                (0u)

/**
 * @brief ADMA2 (Advanced DMA 2) Enable flag.
 * Set to 1u to utilize the high-performance scatter-gather DMA engine
 * supported by the eMMC host controller.
 *
 * @note TWEAKABLE macro mutually exclusive with MSS_EMMC_USE_SDMA
 */
#define MSS_EMMC_USE_ADMA2               (1u)

/**
 * @brief Camera acquisition stream descriptor address
 * @note  As of this version only low non-cached memory regions are supported
 *
 * @note TWEAKABLE macro
 */
#define BSP_CAMERA_ACQ_STREAM_DESC_ADDR (0xC0100000u)

/**
 * @brief DDR apertures accepted as camera acquisition destination.
 *
 * The acquisition DMA descriptor holds a 32-bit AXI address, so the
 * destination image buffer must lie entirely inside one of the 32-bit
 * DDR apertures of the MSS memory map:
 *   - Cached DDR       0x80000000 to 0xBFFFFFFF
 *   - Non-cached DDR   0xC0000000 to 0xCFFFFFFF
 * The 64-bit DDR aliases (0x10_00000000, ...) are NOT usable: their upper
 * address word would be truncated by the descriptor.
 *
 * @note CONST macros
 */
#define BSP_CAMERA_ACQ_DDR_CACHED_MIN       (0x80000000u)
#define BSP_CAMERA_ACQ_DDR_CACHED_MAX       (0xBFFFFFFFu)
#define BSP_CAMERA_ACQ_DDR_NON_CACHED_MIN   (0xC0000000u)
#define BSP_CAMERA_ACQ_DDR_NON_CACHED_MAX   (0xCFFFFFFFu)

/**
 * @brief Camera acquisition DMA timeout in seconds
 *
 * @note TWEAKABLE macro
 */
#define BSP_CAMERA_ACQ_DMA_TIMEOUT      (2u)

/**
 * @brief PAC1934 current-sense shunt resistor value -- in microOhm (uOhm)
 *
 * Used by the board monitoring code to scale the PAC1934 VSENSE and
 * VPOWER raw readings into mA / mW. Applies to all four monitored channels
 * (1: SC 1.8V, 2: SC 3.3V, 3: PR 1.8V, 4: PR 3.3V), which mount identical
 * shunts.
 *
 * @note TWEAKABLE macro -- must match the shunt fitted on the board
 * @note TBD: Confirm the fitted shunt value against the schematic
 */
#define BSP_PAC1934_SHUNT_UOHM              (100000u)

/**
 * @brief Enabling this macro will compute a CRC32 checksum of the captured
 * image
 *
 * @note CONST macro
 */
#define COMPUTE_METADATA_CHECKSUM           (0u)

/**
 * @brief Min and max values for camera acquisition parameters, used for input
 * validation
 *
 * @note CONST macros
 */
#define BSP_EXPOSURE_TIME_MIN_US            (0u)
#define BSP_EXPOSURE_TIME_MAX_US            (60000000u)

#define BSP_TARGET_RESOLUTION_2048          (2048u)
#define BSP_TARGET_RESOLUTION_1024          (1024u)
#define BSP_TARGET_RESOLUTION_512           (512u)

#define BSP_TARGET_RESOLUTION_2048_REG      (0u)
#define BSP_TARGET_RESOLUTION_1024_REG      (1u)
#define BSP_TARGET_RESOLUTION_512_REG       (2u)

#define BSP_PGA_GAIN_MIN                    (0u)
#define BSP_PGA_GAIN_MAX                    (50u)

/* Frame offset limits. BSP_FRAME_OFFSET_MAX is the static maximum; in crop
 * mode the effective maximum depends on the target resolution:
 * (sensor size - target_resolution), i.e. 1536 @512, 1024 @1024, 0 @2048.  */
#define BSP_FRAME_OFFSET_MIN                (0u)
#define BSP_FRAME_OFFSET_MAX                (1536u)
#define BSP_FRAME_OFFSET_MAX_CROP(res)      (BSP_TARGET_RESOLUTION_2048 - (res))

/* Resolution mux values as written to the ACQ_MODE register [3:0]. The HW
 * encoding differs from camera_resolution_mux_t: crop=0, binning=1.        */
#define BSP_RES_MUX_CROP_REG                (0u)
#define BSP_RES_MUX_BINNING_REG             (1u)

#define BSP_HDR_COEFF_A_MIN                 (0u)
#define BSP_HDR_COEFF_A_MAX                 (65535u)
#define BSP_HDR_COEFF_B_MIN                 (0u)
#define BSP_HDR_COEFF_B_MAX                 (65535u)

#define BSP_ADC_OFFSET_MIN                  (0u)
#define BSP_ADC_OFFSET_MAX                  (65535u)

#define BSP_HDR_THRESHOLD_MIN               (0u)
#define BSP_HDR_THRESHOLD_MAX               (4096u)

#define BSP_FPS_MIN                         (1u)
#define BSP_FPS_MAX                         (15u)

#define BSP_FRAME_RESET_TIME                (28672u)

/**
 * @brief Default camera acquisition parameter values.
 *
 * Applied by BSP_camera_reset() when acquisition parameters had previously
 * been set: the reset returns them to these defaults and rewrites the
 * sensor/FPGA registers accordingly.
 *
 * @note The mux / mode defaults expand to camera enum identifiers declared
 * in BSP_Camera.h, so these macros must only be used in translation units
 * that include BSP_Camera.h.
 *
 * @note TWEAKABLE macros
 */
#define BSP_CAMERA_DEFAULT_EXPOSURE_TIME_US (420u)
#define BSP_CAMERA_DEFAULT_PGA_GAIN_TOP     (2u)
#define BSP_CAMERA_DEFAULT_PGA_GAIN_BOTTOM  (38u)
#define BSP_CAMERA_DEFAULT_TARGET_RESOLUTION (BSP_TARGET_RESOLUTION_2048)
#define BSP_CAMERA_DEFAULT_RESOLUTION_MUX   (BSP_RES_MUX_FULL)
#define BSP_CAMERA_DEFAULT_FRAME_OFFSET_X   (0u)
#define BSP_CAMERA_DEFAULT_FRAME_OFFSET_Y   (0u)
#define BSP_CAMERA_DEFAULT_HDR_MUX          (BSP_HDR_MUX_LOW_GAIN)
#define BSP_CAMERA_DEFAULT_HDR_COEFF_A      (420u)
#define BSP_CAMERA_DEFAULT_HDR_COEFF_B      (256u)
#define BSP_CAMERA_DEFAULT_HDR_THRESHOLD    (3003u)
#define BSP_CAMERA_DEFAULT_ADC_OFFSET       (62271u)
#define BSP_CAMERA_DEFAULT_FPS              (5u)
#define BSP_CAMERA_DEFAULT_PATTERN_ENABLE   (0u)
#define BSP_CAMERA_DEFAULT_COMPRESSION_MODE (BSP_RAW)

/**
 * @brief Default offset between the raw HK_TEMP_IMG reading and the DN scale
 * of the GSENSE2020BSI temperature calibration curve.
 *
 * The offset actually used by the conversion is read from the
 * SENSOR_TEMP_CAL_OFFSET register field, so this is the value software is
 * expected to program into that register; the fit line itself lives with the
 * conversion in BSP_Camera.c.
 *
 * @note TWEAKABLE macro
 */
#define BSP_CAMERA_TEMP_RAW_OFFSET_DN       (320)

/**
 * @brief Key used for computing CRC32
 *
 * @note CONST macro
 */
#define BSP_CRC32_KEY                       (0x04c11db7)

#endif  /* !BSP_HSS_BUILD: Application only */

/** @}
 * -----------------------------------------------------------------------------
 */

#ifndef BSP_HSS_BUILD   /* Application only ------------------------------ */

/** ----------------------------------------------------------------------------
 * @name Memory Scrubbing Service Configuration
 *
 * Used by BSP_Memory_Scrubbing.c. See BSP_Memory_Scrubbing.h for the contract
 * of BSP_memory_scrub() and BSP_Memory_Scrubbing.c for the semantics of a
 * scrub pass on each medium.
 *
 * BSP_MEM_DDR and BSP_MEM_NAND take their sub-range from the caller, so the
 * region macros below apply only to the whole-image targets.
 * @{
 */

/**
 * @brief DDR scratch buffer the scrubbing service stages Flash and eMMC
 * regions through.
 *
 * Must hold two NOR sectors side by side: the NOR consistency check reads a
 * sector twice and compares both copies, so the buffer must be at least
 * 2 * BSP_SCRUB_NOR_SECTOR_SIZE. Must lie in the cached DDR aperture and must
 * not overlap SW_IMAGE_ADDR, BSP_CAMERA_CHUNK_DEST_ADDR or any other live
 * buffer.
 *
 * @note TWEAKABLE macros. Confirm against the project memory map.
 */
#define BSP_SCRUB_SCRATCH_ADDR              (0x8A000000u)
#define BSP_SCRUB_SCRATCH_SIZE              (0x00040000u)   /// 256 KB

/**
 * @brief Size of a single PDMA self-copy pass over DDR.
 *
 * Bounded because BSP_ddr_read() polls for completion with a fixed iteration
 * budget (BSP_DDR_PDMA_POLL_TIMEOUT) and gives up silently once it expires.
 * A chunk small enough to complete well inside that budget keeps the scrub
 * honest.
 *
 * @note TWEAKABLE macro
 */
#define BSP_SCRUB_DDR_CHUNK_SIZE            (0x00100000u)   /// 1 MB

/**
 * @brief QSPI NOR erase granule. This is the scrub granule too: the device
 * cannot be erased in anything smaller.
 *
 * @note CONST macro
 */
#define BSP_SCRUB_NOR_SECTOR_SIZE           (0x00010000u)   /// 64 KB

/**
 * @brief NAND geometry, matching the NAND driver (NAND_PAGE_DATA_SIZE /
 * NAND_BLOCK_SIZE in BSP_Nand_Flash.c). The page size is the scrub
 * granule and must not exceed BSP_SCRUB_SCRATCH_SIZE.
 *
 * @note TWEAKABLE macros
 */
#define BSP_SCRUB_NAND_PAGE_SIZE            (8192u)         /// 8 KB
#define BSP_SCRUB_NAND_BLOCK_SIZE           (0x00100000u)   /// 1 MB

/**
 * @brief Marks the NAND target as available to the scrubbing service.
 *
 * Each page is read through BSP_nand_read(). In SDR mode on a v9+ PHY the
 * pages are BCH-8 protected: a corrected page is reported as
 * BSP_SCRUB_ERR_CORRECTED and an uncorrectable one as
 * BSP_SCRUB_ERR_UNCORRECTABLE.
 *
 * @warning On the synchronous (NV-DDR) path the driver returns no ECC
 * status, so a sweep there only proves that every page could be read.
 * While undefined, BSP_memory_scrub(BSP_MEM_NAND, ...) returns
 * BSP_SCRUB_ERR_INTERNAL.
 *
 * @note TWEAKABLE macro
 */
#define BSP_SCRUB_NAND_AVAILABLE

/**
 * @brief Device capacity used to bound a BSP_MEM_NAND sub-range: what the
 * NAND driver addresses (BSP_NAND_DEVICE_SIZE: chip enables CE1..CE4, 4 x
 * 8192 blocks of 1 MB). BSP_Memory_Scrubbing.c checks that the two match.
 *
 * The caller chooses the range; this is the ceiling it is checked against.
 * Only reached when BSP_SCRUB_NAND_AVAILABLE is defined.
 *
 * @note CONST macro
 */
#define BSP_SCRUB_NAND_SIZE                 (0x0000000800000000ULL) /// 32 GB

/**
 * @brief Region scrubbed for BSP_MEM_GOLDEN_SW_IMAGE (golden SW NOR Flash,
 * MSS QSPI @ 0x21000000).
 *
 * Mirrors BSP_GOLDEN_SW_SLOT_BASE_ADDR / BSP_GOLDEN_SW_SLOT_SIZE in
 * BSP_Golden_Update.c. Stops at BOOT_LOG_BASE_ADDR (0x01FD0000): the log ring
 * above it, and the boot-parameter sector above that, are append-only
 * structures owned by BSP_Boot_Loader0 and are swept separately, if at all.
 *
 * @note TWEAKABLE macros
 */
#define BSP_SCRUB_GOLDEN_SW_ADDR            (0x00000000u)
#define BSP_SCRUB_GOLDEN_SW_SIZE            (0x00A00000u)   /// payload only

/**
 * @brief Regions scrubbed for the three bitstream slots of the bitstream NOR
 * Flash (SC QSPI @ 0x37020100).
 *
 * These mirror the slot layout in BSP_Bitstream_Update.c and
 * BSP_Golden_Update.c:
 *   - Golden bitstream  0x00000400 .. 0x009FFFFF  (starts above the SPI
 *                                                  directory at 0x0)
 *   - UPDATE slot       0x00A00000 .. 0x013FFFFF
 *   - IAP slot          0x01400000 .. 0x01DFFFFF
 *
 * @note The golden slot base is not 64 KB aligned; the scrub widens it down
 * to the sector grid, so the sweep also covers the SPI directory. That is
 * read-only here and therefore harmless.
 *
 * @note Device capacity is 32 MB, confirmed: the fitted part is an Infineon
 * S25FL256LAGNFV013, i.e. FL-L family, 256 Mbit. The three slots above
 * therefore fit with 0x00200000 to spare.
 *
 * @note The FL-L family has no internal ECC (unlike the FL-S family), so a
 * read returns whatever the cells hold, uncorrected and unflagged. That is
 * what makes the double-read consistency check in BSP_Memory_Scrubbing.c the
 * only detection available on this device - and, equally, why a NOR scrub can
 * never report BSP_SCRUB_ERR_CORRECTED.
 *
 * @note TWEAKABLE macros. Keep in step with BSP_Bitstream_Update.c.
 */
#define BSP_SCRUB_BS_GOLDEN_ADDR            (0x00000400u)
#define BSP_SCRUB_BS_GOLDEN_SIZE            (0x009FFC00u)

#define BSP_SCRUB_BS_UPDATE_ADDR            (0x00A00000u)
#define BSP_SCRUB_BS_UPDATE_SIZE            (0x00A00000u)

#define BSP_SCRUB_BS_IAP_ADDR               (0x01400000u)
#define BSP_SCRUB_BS_IAP_SIZE               (0x00A00000u)

/**
 * @brief Region scrubbed for BSP_MEM_EMMC_PRIMARY.
 *
 * @note There is no eMMC capacity constant anywhere in the tree, so this
 * bounds the sweep to the SW image region rather than the whole device.
 *
 * @note TWEAKABLE macros
 */
#define BSP_SCRUB_EMMC_SECTOR               (MSS_EMMC_SECTOR_NUMBER)
#define BSP_SCRUB_EMMC_SECTOR_COUNT         (65536u)        /// 32 MB

/** @}
 * -----------------------------------------------------------------------------
 */

/** ----------------------------------------------------------------------------
 * @name USB Mass Storage Gadget Configuration
 * @{
 */

/**
 * @brief eMMC sector window exposed to the external USB host for
 * BSP_USB_TARGET_EMMC_PRIMARY.
 *
 * The host sees exactly this window as the whole drive: LBA 0 over USB is
 * BSP_USB_EMMC_PRIMARY_SECTOR on the device. Keeping it to the SW image
 * region rather than the whole eMMC means a host that decides to write a
 * partition table cannot reach anything else.
 *
 * @note The USBD-MSC class driver converts the host LBA into a 32-bit byte
 * offset, so the window must stay below 4 GiB (8388607 sectors). BSP_USB.c
 * checks this at compile time.
 *
 * @note TWEAKABLE macros. Keep the start in step with MSS_EMMC_SECTOR_NUMBER
 * if the SW image region is moved.
 */
#define BSP_USB_EMMC_PRIMARY_SECTOR         (MSS_EMMC_SECTOR_NUMBER)
#define BSP_USB_EMMC_PRIMARY_SECTOR_COUNT   (65536u)        /// 32 MB

/**
 * @brief Golden SW Flash byte window exposed for BSP_USB_TARGET_QSPI.
 *
 * The device is the QSPI NOR on the MSS QSPI (FLASH_DEVICE_GOLDEN_SW). The
 * window stops at the boot log ring (0x01FD0000), so a host filesystem can
 * reach the golden SW payload but neither the log ring nor the Boot Parameters
 * sector above it.
 *
 * @note The size must be a whole number of 64 KB erase sectors - the write
 * cache below erases and reprograms a full sector at a time. 0x01FD0000 is
 * exactly 509 sectors.
 *
 * @note TWEAKABLE macros. Mirrors BSP_SCRUB_GOLDEN_SW_ADDR /
 * BSP_SCRUB_GOLDEN_SW_SIZE and BSP_GOLDEN_SW_SLOT_BASE_ADDR /
 * BSP_GOLDEN_SW_SLOT_SIZE in BSP_Golden_Update.c; keep all three in step.
 */
#define BSP_USB_QSPI_ADDR                   (0x00000000u)
#define BSP_USB_QSPI_SIZE                   (0x01FD0000u)   /// payload only

/**
 * @brief DDR write-back cache for the QSPI NOR target.
 *
 * NOR cannot be rewritten in place, so the exposed window is mirrored in DDR:
 * a 64 KB block is demand-read on first access, host writes land in the
 * mirror, and dirty blocks are erased and reprogrammed when the host releases
 * the gadget or the Application calls BSP_usb_deinit(). This is the strategy
 * the HSS usbdmsc service uses for its QSPI drive, and the reason for it is
 * wear: writing a 512-byte logical block straight through would erase a whole
 * 64 KB sector per block.
 *
 * The region must hold BSP_USB_QSPI_SIZE bytes, must lie in the cached DDR
 * aperture and must not overlap SW_IMAGE_ADDR, BSP_CAMERA_CHUNK_DEST_ADDR,
 * BSP_SCRUB_SCRATCH_ADDR or any other live buffer. 0x8C000000 leaves the
 * regions below it (up to 0x8A040000) untouched and ends at 0x8DFD0000.
 *
 * @note TWEAKABLE macro. Confirm against the project memory map.
 */
#define BSP_USB_QSPI_CACHE_ADDR             (0x8C000000u)

/** Erase sector size of the QSPI NOR devices; also the cache block size.    */
#define BSP_USB_QSPI_SECTOR_SIZE            (0x00010000u)   /// 64 KB

/**
 * @brief Size of the buffer the SCSI data phases are staged through.
 *
 * Also the eMMC multi-block transfer unit: a full-size chunk takes the eMMC
 * DMA path, anything smaller falls back to single-block transfers. Must be a
 * multiple of MSS_EMMC_BLOCK_SIZE.
 *
 * @note TWEAKABLE macro
 */
#define BSP_USB_MEDIA_BUF_SIZE              (MSS_EMMC_BUFFER_SIZE)

/**
 * @brief Time limit for one eMMC transfer started from the USB interrupt.
 *
 * Measured on MTIME, so it does not depend on how fast the completion poll
 * spins. It exists so a wedged eMMC cannot hold the USB interrupt handler
 * forever; generous because an eMMC can hold its busy signal for hundreds of
 * ms during internal housekeeping. A transfer that runs past it fails, which
 * drops the gadget off the bus (see BSP_USB.c), and is finished off before
 * the next one is started.
 *
 * @note TWEAKABLE macro
 */
#define BSP_USB_EMMC_TIMEOUT_MS             (2000u)

/**
 * @brief Connect / disconnect timing of the gadget.
 *
 * BSP_USB_DISCONNECT_SETTLE_MS: how long the controller stays clocked after
 * soft-disconnect, before it is reset. Soft-connect is a register write the
 * controller makes to the external ULPI PHY; resetting the controller
 * straight away can cut that write short and leave the PHY presenting the
 * device to the host while nothing answers.
 *
 * BSP_USB_RECONNECT_GAP_MS: minimum time the gadget stays disconnected before
 * it connects again, so the host registers a detach and then a fresh attach.
 * A host that saw no detach has no reason to enumerate again. Linux needs
 * ~100 ms of stable line state; this leaves margin.
 *
 * @note TWEAKABLE macros
 */
#define BSP_USB_DISCONNECT_SETTLE_MS        (5u)
#define BSP_USB_RECONNECT_GAP_MS            (500u)

/**
 * @brief Host attach check in BSP_usb_init().
 *
 * After connecting, BSP_usb_init() waits up to BSP_USB_ATTACH_TIMEOUT_MS for
 * the host to configure the gadget (SET_CONFIGURATION). If it does not, the
 * gadget is disconnected for BSP_USB_RECONNECT_GAP_MS and connected again, up
 * to BSP_USB_ATTACH_ATTEMPTS connects in all. This is the BSP-side form of
 * the deinit + init retry the validation client needed.
 *
 * No wait happens when no host is powering the bus: if VBUS does not show
 * within BSP_USB_VBUS_DETECT_MS of connecting, the gadget is left armed for a
 * host plugged in later and BSP_usb_init() returns straight away.
 *
 * Worst case, with a powered host that never configures the gadget,
 * BSP_usb_init() takes ATTEMPTS x (ATTACH_TIMEOUT + RECONNECT_GAP). Set
 * BSP_USB_ATTACH_ATTEMPTS to 0 to skip the check entirely.
 *
 * @note TWEAKABLE macros
 */
#define BSP_USB_ATTACH_TIMEOUT_MS           (3000u)
#define BSP_USB_ATTACH_ATTEMPTS             (3u)
#define BSP_USB_VBUS_DETECT_MS              (100u)

/**
 * @brief Speed the USB device core negotiates for.
 *
 * MSS_USB_DEVICE_HS still falls back to full speed against a USB 1.x host or
 * hub; MSS_USB_DEVICE_FS never negotiates high speed at all.
 *
 * @note TWEAKABLE macro
 */
#define BSP_USB_DEVICE_SPEED                (MSS_USB_DEVICE_HS)

/**
 * @brief SCSI INQUIRY identification, shown by the host as the drive model.
 *
 * @note These are fixed-width, space-padded SCSI fields: exactly 8, 16 and 4
 * characters. Shorter strings must be padded, longer ones will not compile.
 *
 * @note TWEAKABLE macros
 */
#define BSP_USB_INQUIRY_VENDOR_ID           "RFIM    "
#define BSP_USB_INQUIRY_PRODUCT_ID          "OrbSight2 SWIMG "
#define BSP_USB_INQUIRY_PRODUCT_REV         "1.30"

/**
 * @brief USB string descriptors reported during enumeration.
 *
 * @note The serial string is what a host keys its drive cache and drive-letter
 * assignment on. It is a per-build constant here; give each unit a unique
 * value if several boards are ever attached to the same host.
 *
 * @note TWEAKABLE macros
 */
#define BSP_USB_STRING_MANUFACTURER         "RFIM Space"
#define BSP_USB_STRING_PRODUCT              "OrbSight-2 SW Image"
#define BSP_USB_STRING_SERIAL               "ORBSIGHT2-000000000001"
#define BSP_USB_STRING_CONFIG               "CFG-MSC"
#define BSP_USB_STRING_INTERFACE            "Interface-MSC"

/** @}
 * -----------------------------------------------------------------------------
 */

#endif  /* !BSP_HSS_BUILD: Application only */

/** ----------------------------------------------------------------------------
 * @name NAND Flash Configuration
 * @{
 */

/**
 * @brief DDR buffers of the NAND driver (command stream, page staging and
 * ECC scratch; BSP_Nand_Flash.c). The application and the HSS use the same
 * region.
 *
 * The fabric DMA engines are not cache coherent and the driver also uses the
 * non-cached alias of the buffers (address + 0x40000000), so the region must
 * lie in the cached DDR aperture below 0x90000000: the non-cached window is
 * 0xC0000000 - 0xCFFFFFFF.
 *
 * Application: the region must not overlap SW_IMAGE_ADDR, BSP_CAMERA_*_ADDR,
 * BSP_SCRUB_SCRATCH_ADDR, BSP_USB_QSPI_CACHE_ADDR or any other live buffer.
 * 0x8E000000 sits above the USB QSPI cache (ends at 0x8DFD0000) and below
 * the BSP SW registers (0xCFF00000, i.e. 0x8FF00000).
 *
 * HSS: DDR is trained before the boot service reads the Boot Parameters, and
 * the region is overwritten on every NAND access - including the Boot
 * Parameters write after the payload has been loaded - so it must not
 * overlap the payload image (OrbSight-2 payload at 0x80000000; boot image
 * staging at CONFIG_SERVICE_BOOT_DDR_TARGET_ADDR).
 *
 * @note TWEAKABLE macros. Confirm against the project memory map.
 */
#define BSP_NAND_DMA_BUF_ADDR               (0x8E000000u)
#define BSP_NAND_DMA_BUF_SIZE               (0x00040000u)   /// 256 KB

/**
 * @brief Forces the synchronous (NV-DDR) interface on every target.
 *
 * BSP_nand_init() then never falls back to the asynchronous SDR path: not
 * when the ONFI parameter page reports no NV-DDR support, and not when the
 * synchronous READ ID check fails. Undefine it to restore the automatic
 * SDR fallback.
 *
 * @warning A part without NV-DDR (MT29F64G08ADAAA3W on the 64G units), or a
 * PHY whose synchronous reads time out, is not expected to work in this
 * mode: expect BSP_nand_read() to fail. With BOOT_PARAMS_NAND defined the
 * HSS then cannot read the Boot Parameters and falls back to the default
 * boot flow.
 *
 * @note TWEAKABLE macro
 */
#define BSP_NAND_FORCE_SYNC

#ifndef BSP_HSS_BUILD   /* Application only ------------------------------ */

/**
 * @brief Records the step-by-step timing of every NAND page read and page
 * program (BSP_Nand_Flash.c) for the speed breakdown of the NAND unit test.
 *
 * Diagnostics only: a few cycle-counter reads per page. Undefine it in
 * flight builds; the unit test then prints no breakdown.
 *
 * @note TWEAKABLE macro
 */
#define BSP_NAND_PROFILE

/**
 * @brief Pipelines multi-page NAND reads and programs on the NV-DDR path
 * (BSP_Nand_Flash.c): the CPU and DMA work of one page overlaps the NAND's
 * busy time of another (tR / tPROG). Used for 2+ whole pages from an 8-byte
 * aligned buffer; single-page calls are unchanged.
 *
 * Undefine it to go back to the page-by-page path, e.g. if a multi-page
 * transfer fails the NAND unit test (TC-NAND-55..57) while single pages
 * pass.
 *
 * @note TWEAKABLE macro. The HSS build uses the page-by-page path.
 */
#define BSP_NAND_PIPELINE

#endif  /* !BSP_HSS_BUILD: Application only */

/** @}
 * -----------------------------------------------------------------------------
 */

#endif

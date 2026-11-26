/*
 * redwood_mtk_ufs.c: MediaTek MT6835 UFS 2.2 storage block driver for XNU.
 *
 * Exposes partition "xnusys" from UFS LUN 2 as block device /dev/ufs_xnusys
 * and /dev/xnusys so APFS can mount the full iOS 16.5 system container.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);

#define MTK_UFSHCI_PHYS 0x112b0000ULL
#define MTK_UFSHCI_SIZE 0x2400

#define REG_CAP         0x00
#define REG_VER         0x08
#define REG_IS          0x20
#define REG_HCS         0x30
#define REG_HCE         0x34
#define REG_UECPA       0x38
#define REG_UTRLBA      0x50
#define REG_UTRLBAU     0x54
#define REG_UTRLDBR     0x58
#define REG_UTRLCLR     0x5c
#define REG_UTRLRSR     0x60
#define REG_UTRLCNR     0x64
#define REG_UICCMD      0x90
#define REG_UICCMDARG1  0x94
#define REG_UICCMDARG2  0x98
#define REG_UICCMDARG3  0x9c

#define MTK_UFS_LUN     2
#define MTK_UFS_BLOCK   4096
#define MTK_MAX_BLOCKS  16  /* 64 KB per command */

#define UTRD_CT_UFS     (1u << 28)
#define UTRD_DD_IN      (2u << 25)

#define UPIU_COMMAND    0x01
#define UPIU_RESPONSE   0x21
#define UPIU_FLAG_READ  0x40

#define UCD_RESP_OFF    512
#define UCD_PRDT_OFF    1024

/* Transfer request list: 32 slots (1024 bytes), aligned to 1024 */
static uint32_t utrd_buf[1024 / 4] __attribute__((aligned(1024)));

/* Command descriptor: Command UPIU (32) + Response UPIU (32) + PRDT (16*16), aligned to 128 */
static uint8_t ucd_buf[2048] __attribute__((aligned(128)));

/* 64 KB DMA bounce buffer, page-aligned */
static uint8_t data_buf[65536] __attribute__((aligned(4096)));

static vm_offset_t ufs_mmio;
static LCK_GRP_DECLARE(mtk_ufs_grp, "redwood-mtk-ufs");
static LCK_MTX_DECLARE(mtk_ufs_lock, &mtk_ufs_grp);

static uint64_t xnusys_lba;
static uint64_t xnusys_blocks;
static uint64_t xnusys_bytes;
static uint32_t ufs_bsize = MTK_UFS_BLOCK;
static int ufs_bmajor = -1;
static int ufs_cmajor = -1;
static bool ufs_ready = false;

static inline uint32_t hc_read(uint32_t reg)
{
	return *(volatile uint32_t *)(ufs_mmio + reg);
}

static inline void hc_write(uint32_t reg, uint32_t val)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	*(volatile uint32_t *)(ufs_mmio + reg) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static int mtk_ufs_read_hw(uint64_t lba, uint32_t blocks, void *dst)
{
	uint32_t bytes = blocks * MTK_UFS_BLOCK;
	uint64_t data_pa = kvtophys((vm_offset_t)data_buf);
	uint64_t ucd_pa = kvtophys((vm_offset_t)ucd_buf);
	uint64_t utrd_pa = kvtophys((vm_offset_t)utrd_buf);
	uint64_t t0, ns;
	volatile uint32_t *prd;
	volatile uint8_t *resp;

	if (blocks == 0 || blocks > MTK_MAX_BLOCKS) {
		return EINVAL;
	}

	/* Build Command UPIU */
	bzero(ucd_buf, 64);
	ucd_buf[0] = UPIU_COMMAND;
	ucd_buf[1] = UPIU_FLAG_READ;
	ucd_buf[2] = MTK_UFS_LUN;
	ucd_buf[3] = 0; /* tag 0 */
	ucd_buf[12] = (uint8_t)(bytes >> 24);
	ucd_buf[13] = (uint8_t)(bytes >> 16);
	ucd_buf[14] = (uint8_t)(bytes >> 8);
	ucd_buf[15] = (uint8_t)bytes;
	ucd_buf[16] = 0x28; /* READ(10) */
	ucd_buf[18] = (uint8_t)(lba >> 24);
	ucd_buf[19] = (uint8_t)(lba >> 16);
	ucd_buf[20] = (uint8_t)(lba >> 8);
	ucd_buf[21] = (uint8_t)lba;
	ucd_buf[23] = (uint8_t)(blocks >> 8);
	ucd_buf[24] = (uint8_t)blocks;

	/* Build PRDT */
	prd = (volatile uint32_t *)(ucd_buf + UCD_PRDT_OFF);
	prd[0] = (uint32_t)data_pa;
	prd[1] = (uint32_t)(data_pa >> 32);
	prd[2] = 0;
	prd[3] = bytes - 1;

	/* Build UTRD */
	utrd_buf[0] = UTRD_CT_UFS | UTRD_DD_IN;
	utrd_buf[1] = 0;
	utrd_buf[2] = 0x0f; /* OCS_INVALID */
	utrd_buf[3] = 0;
	utrd_buf[4] = (uint32_t)ucd_pa;
	utrd_buf[5] = (uint32_t)(ucd_pa >> 32);
	utrd_buf[6] = ((UCD_RESP_OFF / 4) << 16) | (UCD_RESP_OFF / 4);
	utrd_buf[7] = ((UCD_PRDT_OFF / 4) << 16) | 1;

	FlushPoC_DcacheRegion((vm_offset_t)ucd_buf, sizeof(ucd_buf));
	FlushPoC_DcacheRegion((vm_offset_t)utrd_buf, 32);
	FlushPoC_DcacheRegion((vm_offset_t)data_buf, bytes);

	/* Ensure list is running with our address */
	if ((hc_read(REG_UTRLRSR) & 1) == 0 || hc_read(REG_UTRLBA) != (uint32_t)utrd_pa) {
		hc_write(REG_UTRLRSR, 0);
		for (t0 = mach_absolute_time(); (hc_read(REG_UTRLRSR) & 1);) {
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			if (ns > 5000000ULL) break;
			__builtin_arm_yield();
		}
		hc_write(REG_UTRLBA, (uint32_t)utrd_pa);
		hc_write(REG_UTRLBAU, (uint32_t)(utrd_pa >> 32));
		hc_write(REG_UTRLRSR, 1);
	}

	/* Wait for HCS.UTRLRDY before ringing Doorbell */
	while ((hc_read(REG_HCS) & 2) == 0) {
		__builtin_arm_yield();
	}

	/* Ring Doorbell */
	hc_write(REG_UTRLDBR, 1);

	/* Wait for completion */
	t0 = mach_absolute_time();
	while (hc_read(REG_UTRLDBR) & 1) {
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns > 1000000000ULL) { /* 1 second */
			printf("ufs_mtk: read timeout at lba %llu (doorbell %08x)\n", lba, hc_read(REG_UTRLDBR));
			return ETIMEDOUT;
		}
		__builtin_arm_yield();
	}

	/* Clear completion notification and IS */
	hc_write(REG_UTRLCNR, 1);
	hc_write(REG_IS, hc_read(REG_IS));

	FlushPoC_DcacheRegion((vm_offset_t)utrd_buf, 32);
	FlushPoC_DcacheRegion((vm_offset_t)data_buf, bytes);

	if ((utrd_buf[2] & 0xff) != 0) {
		printf("ufs_mtk: read failed at lba %llu, ocs=0x%02x\n", lba, utrd_buf[2] & 0xff);
		return EIO;
	}

	resp = (volatile uint8_t *)(ucd_buf + UCD_RESP_OFF);
	if ((resp[0] & 0x3f) != UPIU_RESPONSE || resp[6] != 0 || resp[7] != 0) {
		printf("ufs_mtk: SCSI error at lba %llu: resp=0x%02x scsi_status=0x%02x\n", lba, resp[6], resp[7]);
		return EIO;
	}

	if (dst != NULL) {
		memcpy(dst, data_buf, bytes);
	}
	return 0;
}

static int mtk_ufs_read(uint64_t byte_off, uint32_t byte_cnt, void *dst)
{
	uint8_t *out = (uint8_t *)dst;
	int err = 0;

	lck_mtx_lock(&mtk_ufs_lock);
	while (byte_cnt > 0 && err == 0) {
		uint64_t cur_lba = xnusys_lba + (byte_off / MTK_UFS_BLOCK);
		uint32_t in_blk_off = (uint32_t)(byte_off % MTK_UFS_BLOCK);
		uint32_t chunk_bytes;

		if (in_blk_off != 0 || byte_cnt < MTK_UFS_BLOCK) {
			chunk_bytes = MTK_UFS_BLOCK - in_blk_off;
			if (chunk_bytes > byte_cnt) chunk_bytes = byte_cnt;
			err = mtk_ufs_read_hw(cur_lba, 1, NULL);
			if (err == 0) {
				memcpy(out, data_buf + in_blk_off, chunk_bytes);
			}
		} else {
			uint32_t blks = byte_cnt / MTK_UFS_BLOCK;
			if (blks > MTK_MAX_BLOCKS) blks = MTK_MAX_BLOCKS;
			chunk_bytes = blks * MTK_UFS_BLOCK;
			err = mtk_ufs_read_hw(cur_lba, blks, out);
		}
		if (err == 0) {
			byte_off += chunk_bytes;
			out += chunk_bytes;
			byte_cnt -= chunk_bytes;
		}
	}
	lck_mtx_unlock(&mtk_ufs_lock);
	return err;
}

static bool find_xnusys(void)
{
	static uint8_t sector[4096];
	static uint8_t entries[4096 * 4];
	uint64_t ent_lba;
	uint32_t num_ent, ent_sz;
	uint32_t bs;
	uint64_t bc;

	/* Read LBA 1 (Primary GPT Header) */
	if (mtk_ufs_read_hw(1, 1, sector) != 0) {
		printf("ufs_mtk: failed to read LBA 1\n");
		return false;
	}
	if (memcmp(sector, "EFI PART", 8) != 0) {
		printf("ufs_mtk: LBA 1 does not contain EFI PART signature\n");
		return false;
	}
	memcpy(&ent_lba, sector + 72, 8);
	memcpy(&num_ent, sector + 80, 4);
	memcpy(&ent_sz, sector + 84, 4);

	if (num_ent > 128 || ent_sz != 128) {
		printf("ufs_mtk: unexpected GPT layout: num_ent=%u ent_sz=%u\n", num_ent, ent_sz);
		return false;
	}

	uint32_t ent_blocks = (num_ent * ent_sz + MTK_UFS_BLOCK - 1) / MTK_UFS_BLOCK;
	if (mtk_ufs_read_hw(ent_lba, ent_blocks, entries) != 0) {
		printf("ufs_mtk: failed to read partition entries\n");
		return false;
	}

	for (uint32_t i = 0; i < num_ent; i++) {
		const uint8_t *e = entries + i * ent_sz;
		const char target[] = "xnusys";
		bool match = true;
		for (int k = 0; target[k]; k++) {
			if (e[56 + 2 * k] != (uint8_t)target[k] || e[57 + 2 * k] != 0) {
				match = false;
				break;
			}
		}
		if (match && e[56 + 2 * 6] == 0 && e[57 + 2 * 6] == 0) {
			memcpy(&xnusys_lba, e + 32, 8);
			uint64_t last_lba;
			memcpy(&last_lba, e + 40, 8);
			xnusys_blocks = last_lba - xnusys_lba + 1;
			break;
		}
	}

	if (xnusys_lba == 0) {
		printf("ufs_mtk: partition 'xnusys' not found in GPT\n");
		return false;
	}

	/* Verify APFS Superblock (NXSB) at offset 32 of xnusys */
	if (mtk_ufs_read_hw(xnusys_lba, 1, sector) != 0) {
		printf("ufs_mtk: failed to read xnusys start block\n");
		return false;
	}
	if (*(uint32_t *)(sector + 32) != 0x4253584e) { /* "NXSB" */
		printf("ufs_mtk: partition xnusys has no NXSB superblock\n");
		return false;
	}
	bs = *(uint32_t *)(sector + 36);
	memcpy(&bc, sector + 40, 8);
	xnusys_bytes = bc * bs;

	printf("ufs_mtk: found partition xnusys at LBA %llu (%llu MB), verified NXSB container %llu MB\n",
	    xnusys_lba, (xnusys_blocks * MTK_UFS_BLOCK) >> 20, xnusys_bytes >> 20);
	return true;
}

static int mtk_ufs_open(__unused dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	return (flags & FWRITE) ? EROFS : 0;
}

static int mtk_ufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static void mtk_ufs_strategy(buf_t bp)
{
	uint32_t minor_num = (uint32_t)minor(buf_device(bp));
	uint64_t byte_off;
	uint32_t count = buf_count(bp);
	uint8_t *data = (uint8_t *)buf_dataptr(bp);
	int err = 0;

	if (minor_num > 1) {
		buf_seterror(bp, ENXIO);
		buf_biodone(bp);
		return;
	}

	if (!(buf_flags(bp) & B_READ)) {
		buf_seterror(bp, EROFS);
		buf_biodone(bp);
		return;
	}

	byte_off = (uint64_t)buf_blkno(bp) * ufs_bsize;

	if (byte_off >= xnusys_bytes) {
		buf_setresid(bp, count);
		buf_seterror(bp, byte_off == xnusys_bytes ? 0 : EINVAL);
		buf_biodone(bp);
		return;
	}

	if (byte_off + count > xnusys_bytes) {
		count = (uint32_t)(xnusys_bytes - byte_off);
	}

	err = mtk_ufs_read(byte_off, count, data);
	buf_setresid(bp, err ? count : (buf_count(bp) - count));
	if (err) {
		buf_seterror(bp, err);
	}
	buf_biodone(bp);
}

static int mtk_ufs_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = ufs_bsize;
		return 0;
	case DKIOCSETBLOCKSIZE:
		if (*(uint32_t *)data < 512 || *(uint32_t *)data > MTK_UFS_BLOCK ||
		    (*(uint32_t *)data & (*(uint32_t *)data - 1)) != 0) {
			return EINVAL;
		}
		ufs_bsize = *(uint32_t *)data;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*(uint32_t *)data = MTK_UFS_BLOCK;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = xnusys_bytes / ufs_bsize;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 0;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = sizeof(data_buf) / ufs_bsize;
		return 0;
	default:
		return ENOTTY;
	}
}

static int mtk_ufs_size(__unused dev_t dev)
{
	return (int)ufs_bsize;
}

static int mtk_ufs_read_cdev(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t size = xnusys_bytes;
	int error = 0;

	if (uio_offset(uio) < 0) {
		return EINVAL;
	}
	while (error == 0 && uio_resid(uio) > 0 && (uint64_t)uio_offset(uio) < size) {
		uint64_t at = (uint64_t)uio_offset(uio);
		uint64_t want = (uint64_t)uio_resid(uio);

		if (want > sizeof(data_buf)) {
			want = sizeof(data_buf);
		}
		if (want > size - at) {
			want = size - at;
		}
		error = mtk_ufs_read(at, (uint32_t)want, data_buf);
		if (error == 0) {
			error = uiomove((caddr_t)data_buf, (int)want, uio);
		}
	}
	return error;
}

static const struct bdevsw mtk_ufs_bdevsw = {
	.d_open     = mtk_ufs_open,
	.d_close    = mtk_ufs_close,
	.d_strategy = mtk_ufs_strategy,
	.d_ioctl    = mtk_ufs_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = mtk_ufs_size,
	.d_type     = D_DISK,
};

static const struct cdevsw mtk_ufs_cdevsw = {
	.d_open       = mtk_ufs_open,
	.d_close      = mtk_ufs_close,
	.d_read       = mtk_ufs_read_cdev,
	.d_write      = eno_rdwrt,
	.d_ioctl      = mtk_ufs_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

static bool mtk_ufs_link_startup(void)
{
	uint64_t t0, ns;
	uint32_t val;

	if (hc_read(REG_HCS) & 1) {
		(void)hc_read(REG_UECPA);
		printf("ufs_mtk: link UP (hcs=0x%08x, hce=0x%08x)\n", hc_read(REG_HCS), hc_read(REG_HCE));
		return true;
	}

	for (int attempt = 0; attempt < 2; attempt++) {
		for (t0 = mach_absolute_time(); !(hc_read(REG_HCS) & 8);) {
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			if (ns > 1000000000ULL) {
				printf("ufs_mtk: timeout waiting for UCRDY\n");
				return false;
			}
			__builtin_arm_yield();
		}

		hc_write(REG_IS, 0x0500);
		hc_write(REG_UICCMDARG1, 0);
		hc_write(REG_UICCMDARG2, 0);
		hc_write(REG_UICCMDARG3, 0);
		hc_write(REG_UICCMD, 0x16);

		for (t0 = mach_absolute_time(); !(hc_read(REG_IS) & 0x400);) {
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			if (ns > 1500000000ULL) {
				printf("ufs_mtk: timeout waiting for UCCS\n");
				return false;
			}
			__builtin_arm_yield();
		}

		hc_write(REG_IS, 0x400);

		val = hc_read(REG_UICCMDARG2);
		if ((val & 0xff) != 0) {
			printf("ufs_mtk: DME_LINK_STARTUP error 0x%02x\n", val & 0xff);
			continue;
		}

		if (!(hc_read(REG_HCS) & 1)) {
			printf("ufs_mtk: device not present after link startup\n");
			continue;
		}
	}

	(void)hc_read(REG_UECPA);
	printf("ufs_mtk: link startup OK (arg2=0x%02x, hcs=0x%08x)\n",
	    hc_read(REG_UICCMDARG2) & 0xff, hc_read(REG_HCS));
	return true;
}

void redwood_mtk_ufs_init(void)
{
	uint32_t hce, hcs, ver, cap;

	ufs_mmio = ml_io_map(MTK_UFSHCI_PHYS, MTK_UFSHCI_SIZE);
	if (!ufs_mmio) {
		printf("ufs_mtk: ml_io_map failed\n");
		return;
	}

	hce = hc_read(REG_HCE);
	hcs = hc_read(REG_HCS);
	ver = hc_read(REG_VER);
	cap = hc_read(REG_CAP);

	printf("ufs_mtk: MMIO 0x%llx mapped; ver=0x%08x cap=0x%08x hce=0x%08x hcs=0x%08x\n",
	    MTK_UFSHCI_PHYS, ver, cap, hce, hcs);

	if (!(hce & 1)) {
		uint64_t t0, ns;
		hc_write(REG_HCE, 1);
		for (t0 = mach_absolute_time(); !(hc_read(REG_HCE) & 1);) {
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			if (ns > 1000000000ULL) {
				printf("ufs_mtk: host controller enable timeout\n");
				return;
			}
			__builtin_arm_yield();
		}
	}

	if (!mtk_ufs_link_startup()) {
		return;
	}

	if (!find_xnusys()) {
		return;
	}

	ufs_bmajor = bdevsw_add(-1, &mtk_ufs_bdevsw);
	if (ufs_bmajor < 0) {
		printf("ufs_mtk: bdevsw_add failed\n");
		return;
	}
	ufs_cmajor = cdevsw_add_with_bdev(-1, &mtk_ufs_cdevsw, ufs_bmajor);
	if (ufs_cmajor < 0) {
		printf("ufs_mtk: cdevsw_add failed\n");
		return;
	}

	/* Register /dev/ufs_xnusys and /dev/xnusys */
	devfs_make_node(makedev(ufs_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs_xnusys");
	devfs_make_node(makedev(ufs_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs_xnusys");
	devfs_make_node(makedev(ufs_bmajor, 1), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "xnusys");
	devfs_make_node(makedev(ufs_cmajor, 1), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rxnusys");

	ufs_ready = true;
	printf("ufs_mtk: registered /dev/ufs_xnusys and /dev/xnusys (major %d, %d)\n", ufs_bmajor, ufs_cmajor);
}

int redwood_mtk_ufs_root(dev_t *root)
{
	if (!ufs_ready) {
		redwood_mtk_ufs_init();
	}
	if (!ufs_ready || ufs_bmajor < 0) {
		return ENXIO;
	}
	*root = makedev(ufs_bmajor, 0);
	return 0;
}

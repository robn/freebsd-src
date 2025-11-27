/*-
 * Copyright (c) 2012 Andriy Gapon <avg@FreeBSD.org>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef _BOOT_LIBZFS_H_
#define _BOOT_LIBZFS_H_

#include <zfsimpl.h>

#ifdef LOADER_GELI_SUPPORT
#include <crypto/intake.h>
#endif


#if SAFE_TO_INCLUDE_ZFS_H_HERE
#include <sys/fs/zfs.h>
#else
/*
 * XXX maybe this is the new sys/zfs_bootenv.h and its public, but not sure -
 *     openzfs headers are chaotic either way, and I'm gonna churn them like
 *     crazy over the next year. happy to take guidance here!
 *       -- robn, 2025-11-27
 */
#define	ZFS_BE_VERSION		"version"
enum zfs_bootenv_version {
	ZFS_BE_VERSION_GRUBENV	= 0,
	ZFS_BE_VERSION_NVLIST	= 1,
};
#define	ZFS_BE_GRUB_ENVMAP	"grub:envmap"
#define	ZFS_BE_LOADER_FREEBSD	"freebsd"
#define	ZFS_BE_BOOTONCE		"bootonce"
#define	ZFS_BE_BOOTONCE_USED	"bootonce-used"
#define	ZFS_BE_NVSTORE		"nvstore"
#endif

#define	FREEBSD_BOOTONCE	ZFS_BE_LOADER_FREEBSD ":" ZFS_BE_BOOTONCE
#define	FREEBSD_BOOTONCE_USED	ZFS_BE_LOADER_FREEBSD ":" ZFS_BE_BOOTONCE_USED
#define	FREEBSD_NVSTORE		ZFS_BE_LOADER_FREEBSD ":" ZFS_BE_NVSTORE


#include "nvlist.h"

#define	ZFS_MAXNAMELEN	256

/*
 * ZFS fully-qualified device descriptor.
 */
struct zfs_devdesc {
	struct devdesc	dd;		/* Must be first. */
	uint64_t	pool_guid;
	uint64_t	root_guid;
};

char	*zfs_fmtdev(struct devdesc *);
int	zfs_probe_dev(const char *devname, uint64_t *pool_guid, bool part_too);
int	zfs_list(const char *name);
int	zfs_get_bootonce(void *, const char *, char *, size_t);
int	zfs_get_bootenv(void *, nvlist_t **);
int	zfs_set_bootenv(void *, nvlist_t *);
int	zfs_attach_nvstore(void *);
uint64_t ldi_get_size(void *);
void	init_zfs_boot_options(const char *currdev);

int	zfs_bootenv(const char *name);
int	zfs_attach_nvstore(void *);
int	zfs_belist_add(const char *name, uint64_t __unused);
int	zfs_set_env(void);

nvlist_t *vdev_read_bootenv(vdev_t *);

extern struct devsw zfs_dev;
extern struct fs_ops zfs_fsops;

#endif /*_BOOT_LIBZFS_H_*/

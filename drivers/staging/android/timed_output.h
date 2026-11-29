/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2008 Google, Inc. */

#ifndef _LINUX_TIMED_OUTPUT_H
#define _LINUX_TIMED_OUTPUT_H

struct device;

struct timed_output_dev {
	const char *name;
	void (*enable)(struct timed_output_dev *tdev, int timeout_ms);
	int (*get_time)(struct timed_output_dev *tdev);
	struct device *dev;
};

int timed_output_dev_register(struct timed_output_dev *tdev);
void timed_output_dev_unregister(struct timed_output_dev *tdev);

#endif

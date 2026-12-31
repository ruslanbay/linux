# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_EXYNOS_ASV_ARM)	+= exynos5422-asv.o
obj-$(CONFIG_EXYNOS_CHIPID)	+= exynos_chipid.o
exynos_chipid-y			+= exynos-chipid.o exynos-asv.o

obj-$(CONFIG_EXYNOS_USI)	+= exynos-usi.o

obj-$(CONFIG_EXYNOS_PMU)	+= exynos_pmu.o
exynos_pmu-y			+= exynos-pmu.o gs101-pmu.o
obj-$(CONFIG_EXYNOS9810_CPU_PM)	+= exynos9810-cpucl1.o exynos9810-cpupm.o

obj-$(CONFIG_EXYNOS_PMU_ARM_DRIVERS)	+= exynos3250-pmu.o exynos4-pmu.o \
					exynos5250-pmu.o exynos5420-pmu.o
obj-$(CONFIG_EXYNOS_REGULATOR_COUPLER) += exynos-regulator-coupler.o
obj-$(CONFIG_S9P_CLKGATE)	+= s9p-clkgate.o
obj-$(CONFIG_S9P_ACPM)	+= s9p-acpm.o s9p-g3d.o s9p-g3d-pd.o

obj-$(CONFIG_EXYNOS9810_MFC_PD)	+= exynos9810-mfc-pd.o
obj-$(CONFIG_EXYNOS9810_PM)	+= exynos9810-pm.o

obj-$(CONFIG_SAMSUNG_PM_CHECK)	+= s3c-pm-check.o

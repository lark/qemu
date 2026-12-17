# Board device trees.  A pre-built DTB may also be supplied with -dtb.
dtc = find_program('dtc', required: false)

if dtc.found()
  # The DTB is a source of the machine code: building the board has to
  # regenerate it, otherwise a stale tree would be used at run time.
  arbator_dtb = custom_target('tl-r5408pb-ac.dtb',
                              input: 'tl-r5408pb-ac.dts',
                              output: 'tl-r5408pb-ac.dtb',
                              build_by_default: true,
                              command: [dtc, '-I', 'dts', '-O', 'dtb',
                                        '-o', '@OUTPUT@', '@INPUT@'],
                              install: true,
                              install_dir: qemu_datadir / 'dtb')

  arm_common_ss.add(when: 'CONFIG_ARBATOR_ARM', if_true: arbator_dtb)
endif

arm_common_ss.add(when: 'CONFIG_ARBATOR_ARM',
                  if_true: files('arbator.c', 'en7523-soc.c', 'tl-r5408pb-ac.c'))

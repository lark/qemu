# arbator-net.c resolves the per-port host backend properties; arbator.c
# hosts the LZMA-alone decompressor / kernel-buffer loader used by boards
# that boot a vendor kernel out of flash, so link liblzma only if found.
system_ss.add(when: 'CONFIG_ARBATOR', if_true: files('arbator-net.c'))

if lzma.found()
  system_ss.add(when: 'CONFIG_ARBATOR', if_true: [files('arbator.c'), lzma])
else
  system_ss.add(when: 'CONFIG_ARBATOR', if_true: files('arbator.c'))
endif
specific_ss.add(when: 'CONFIG_ARBATOR',
                if_true: files('urm/arbator-urm.c'))

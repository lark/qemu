contrib_plugins = [
'bbv.c',
'cache.c',
'cflow.c',
'drcov.c',
'execlog.c',
'hotblocks.c',
'hotpages.c',
'howvec.c',
'hwprofile.c',
'ips.c',
'oct_isasm.c',
'oct_memcov.c',
'stoptrigger.c',
'traps.c',
'uftrace.c',
]

if host_os != 'windows'
  # lockstep uses socket.h
  contrib_plugins += 'lockstep.c'
endif

if host_os == 'linux'
  # dlcall passes guest calls through to host libraries; linux-user only
  contrib_plugins += 'dlcall.c'
  # arb_urm uses the private arbator URM ABI exported on ELF hosts
  contrib_plugins += 'arb_urm.c'
endif

if 'cpp' in all_languages
  contrib_plugins += 'cpp.cpp'
endif

t = []
if get_option('plugins')
  foreach i : contrib_plugins
    inc = []
    if i == 'arb_urm.c'
      inc += include_directories('../../include/hw/arbator')
    endif
    t += shared_module(fs.stem(i), files(i),
                       include_directories: inc,
                       dependencies: plugins_deps)
  endforeach
endif
if t.length() > 0
  alias_target('contrib-plugins', t)
else
  run_target('contrib-plugins', command: [python, '-c', ''])
endif

plugin_modules += t

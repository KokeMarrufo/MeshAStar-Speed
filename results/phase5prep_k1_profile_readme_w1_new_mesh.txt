Analysis of sampling mesh_astar (pid 34597) every 1 millisecond
Process:         mesh_astar [34597]
Path:            /private/tmp/*/mesh_astar
Load Address:    0x100358000
Identifier:      mesh_astar
Version:         0
Code Type:       ARM64
Platform:        macOS
Parent Process:  zsh [34477]
Target Type:     live task

Date/Time:       2026-11-07 23:37:12.160 -0500
Launch Time:     2026-11-07 23:37:12.139 -0500
OS Version:      macOS 26.6.2 (25G83)
Report Version:  7
Analysis Tool:   /usr/bin/sample
----

Call graph:
    3132 Thread_6586161   DispatchQueue_1: com.apple.main-thread  (serial)
      3132 start  (in dyld) + 6992  [0x180cb84e4]
        3132 main  (in mesh_astar) + 4304  [0x1003655bc]
          1815 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 15644  [0x100377078]
          + 1765 s4d::Tree::pop_best()  (in mesh_astar) + 208,120,...  [0x10037f81c,0x10037f7c4,...]
          + 50 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16452,16756,...  [0x1003773a0,0x1003774d0,...]
          502 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 15876  [0x100377160]
          + 418 s4d::MeshPlanner::jump_scan(s4d::Node const&, s4d::FinEntry const*&, int&, int&)  (in mesh_astar) + 212,72,...  [0x100383144,0x1003830b8,...]
          + 84 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16452,16756,...  [0x1003773a0,0x1003774d0,...]
          386 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16812  [0x100377508]
          + 386 s4d::MeshPlanner::heuristic(int, int, int, bool)  (in mesh_astar) + 268,292,...  [0x100383288,0x1003832a0,...]
          179 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16668  [0x100377478]
          + 169 s4d::MeshPlanner::prune_scan(int, int, int)  (in mesh_astar) + 72,212,...  [0x10038334c,0x1003833d8,...]
          + 10 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 17088,16672,...  [0x10037761c,0x10037747c,...]
          165 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16952  [0x100377594]
          + 127 s4d::Tree::push(int)  (in mesh_astar) + 264,312,...  [0x10037f6dc,0x10037f70c,...]
          + 38 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16480,17088,...  [0x1003773bc,0x10037761c,...]
          35 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16936  [0x100377584]
          + 29 s4d::Tree::alloc(int, int, int, float, float, int, int, bool)  (in mesh_astar) + 88,36,...  [0x100382890,0x10038285c,...]
          + 6 s4d::Tree::alloc(int, int, int, float, float, int, int, bool)  (in mesh_astar) + 324  [0x10038297c]
          +   6 _platform_memmove  (in libsystem_platform.dylib) + 88,100  [0x18108d3b8,0x18108d3c4]
          25 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16376  [0x100377354]
          + 23 s4d::Tree::push(int)  (in mesh_astar) + 312,296,...  [0x10037f70c,0x10037f6fc,...]
          + 2 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16996,17088  [0x1003775c0,0x10037761c]
          13 s4d::Tree::alloc(int, int, int, float, float, int, int, bool)  (in mesh_astar) + 404,400  [0x1003829cc,0x1003829c8]
          7 s4d::Tree::push(int)  (in mesh_astar) + 360  [0x10037f73c]
          3 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16360  [0x100377344]
          + 3 s4d::Tree::alloc(int, int, int, float, float, int, int, bool)  (in mesh_astar) + 80,88,...  [0x100382888,0x100382890,...]
          1 s4d::Tree::pop_best()  (in mesh_astar) + 612  [0x10037f9b0]
          1 s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 16236  [0x1003772c8]
            1 s4d::MeshPlanner::heuristic(int, int, int, bool)  (in mesh_astar) + 64  [0x1003831bc]

Total number in stack (recursive counted multiple, when >=5):
        5       s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar) + 0  [0x10037335c]

Sort by top of stack, same collapsed (when >= 5):
        s4d::Tree::pop_best()  (in mesh_astar)        1766
        s4d::MeshPlanner::jump_scan(s4d::Node const&, s4d::FinEntry const*&, int&, int&)  (in mesh_astar)        418
        s4d::MeshPlanner::heuristic(int, int, int, bool)  (in mesh_astar)        387
        s4d::run_single_4d(s4d::Options4D const&)  (in mesh_astar)        184
        s4d::MeshPlanner::prune_scan(int, int, int)  (in mesh_astar)        169
        s4d::Tree::push(int)  (in mesh_astar)        157
        s4d::Tree::alloc(int, int, int, float, float, int, int, bool)  (in mesh_astar)        45
        _platform_memmove  (in libsystem_platform.dylib)        6

Binary Images:
       0x100358000 -        0x10038938b +mesh_astar (0) <4B382BC8-BFED-3835-B3DD-CFCE58FF44B1> /tmp/*/mesh_astar
       0x180c10000 -        0x180c62b4b  libobjc.A.dylib (951.7) <03BD9E32-CF0A-37B0-898A-3CE8DE06D842> /usr/lib/libobjc.A.dylib
       0x180c63000 -        0x180c97d58  libdyld.dylib (1387) <957F93B3-8805-39C7-9C51-EDD1715F550E> /usr/lib/system/libdyld.dylib
       0x180c98000 -        0x180d4b4ff  dyld (1.0.0 - 1387) <74E52480-C2BD-3C8D-812D-95FE2B74A096> /usr/lib/dyld
       0x180d4c000 -        0x180d4f228  libsystem_blocks.dylib (96) <E0AC1231-27AA-3A13-8FAC-41D5802B1F3C> /usr/lib/system/libsystem_blocks.dylib
       0x180d50000 -        0x180da455f  libxpc.dylib (3102.160.5) <33E44C2D-D65E-37A6-B85F-1A4CF524A050> /usr/lib/system/libxpc.dylib
       0x180da5000 -        0x180dc59ff  libsystem_trace.dylib (1861.160.4) <93F1DD8C-6CD9-32B9-B222-D23DA5D161B4> /usr/lib/system/libsystem_trace.dylib
       0x180dc6000 -        0x180e745f7  libcorecrypto.dylib (1922.160.10) <0642DDAD-4771-3C82-805C-E7C6701C1461> /usr/lib/system/libcorecrypto.dylib
       0x180e75000 -        0x180ec5257  libsystem_malloc.dylib (812.160.5) <D969A907-3E43-3951-9365-8C2DB3812E9D> /usr/lib/system/libsystem_malloc.dylib
       0x180ec6000 -        0x180f0d23f  libdispatch.dylib (1542.160.2) <B2000CD5-F580-314A-A141-E036719D854E> /usr/lib/system/libdispatch.dylib
       0x180f0e000 -        0x180f10ffb  libsystem_featureflags.dylib (103) <FEE12F9C-344B-33B3-8EDD-283580EF1C67> /usr/lib/system/libsystem_featureflags.dylib
       0x180f11000 -        0x180f921e7  libsystem_c.dylib (1752.160.4) <D77CEB62-AFF6-3CEC-BA9B-4F057FBE2EB5> /usr/lib/system/libsystem_c.dylib
       0x180f93000 -        0x181023ae7  libc++.1.dylib (2100.43) <F0FD393C-15BC-3C75-A19D-897F7B225C78> /usr/lib/libc++.1.dylib
       0x181024000 -        0x18103e75f  libc++abi.dylib (2100.43) <F38A9C58-22AB-3798-BBAE-8DCD9CC0CE27> /usr/lib/libc++abi.dylib
       0x18103f000 -        0x18107c2e7  libsystem_kernel.dylib (12377.161.14) <C6A4A4CB-92E6-3BAF-AAE0-E8306259209A> /usr/lib/system/libsystem_kernel.dylib
       0x18107d000 -        0x181089b3b  libsystem_pthread.dylib (539.100.4) <A373F0B0-9880-326A-88B4-DD8BE4E33072> /usr/lib/system/libsystem_pthread.dylib
       0x18108a000 -        0x181092963  libsystem_platform.dylib (375.120.2) <EDB83A19-EC17-32DE-9350-6145970A85D6> /usr/lib/system/libsystem_platform.dylib
       0x181093000 -        0x1810c26eb  libsystem_info.dylib (600) <9B5FB84B-31AD-3EA7-8F89-8C700D369DC8> /usr/lib/system/libsystem_info.dylib
       0x185060000 -        0x185069e5f  libsystem_darwin.dylib (1752.160.4) <8E07D22E-CE5A-38A0-B091-5B0338C326F5> /usr/lib/system/libsystem_darwin.dylib
       0x1854cb000 -        0x1854dd1b6  libsystem_notify.dylib (348.160.3) <15799128-6CBD-30D6-A2BB-B9D02B4470C0> /usr/lib/system/libsystem_notify.dylib
       0x18779c000 -        0x1877b6f7b  libsystem_networkextension.dylib (2226.161.1) <9C7B1EEB-47BE-3791-93A9-CFC693CB9417> /usr/lib/system/libsystem_networkextension.dylib
       0x187839000 -        0x187850fdf  libsystem_asl.dylib (406) <54439739-33EE-3273-839F-CBA67D7F5CB1> /usr/lib/system/libsystem_asl.dylib
       0x1893f2000 -        0x1893fa387  libsystem_symptoms.dylib (2169.160.3) <229122B9-B8B1-3F2F-870E-8650AE3C4FB5> /usr/lib/system/libsystem_symptoms.dylib
       0x18d697000 -        0x18d6cf5b7  libsystem_containermanager.dylib (725.160.3) <14B2A47F-19C8-392F-8FDB-FE8AE375DD41> /usr/lib/system/libsystem_containermanager.dylib
       0x18eaa9000 -        0x18eaad5d7  libsystem_configuration.dylib (1405.160.3) <D8D6280B-783D-3550-BDBA-2861AE40604F> /usr/lib/system/libsystem_configuration.dylib
       0x18eaae000 -        0x18eab499f  libsystem_sandbox.dylib (2680.160.6) <54688162-B50D-3D31-A1E8-7B9766D3530D> /usr/lib/system/libsystem_sandbox.dylib
       0x190109000 -        0x19010c1fb  libquarantine.dylib (196.160.2) <EEE5AADB-52E1-3C4C-881A-70405770B1F1> /usr/lib/system/libquarantine.dylib
       0x1908a8000 -        0x1908aed03  libsystem_coreservices.dylib (191.5.1) <D4ACD2AC-5702-3C45-85A0-300B2C2D19E1> /usr/lib/system/libsystem_coreservices.dylib
       0x190e37000 -        0x190e74a77  libsystem_m.dylib (3312.100.1) <B54FBE99-DB0B-32C7-ABDD-C2206DF606A4> /usr/lib/system/libsystem_m.dylib
       0x190e76000 -        0x190e79527  libmacho.dylib (1387) <949131E5-BDA2-39BA-AA50-62651BB51802> /usr/lib/system/libmacho.dylib
       0x190e93000 -        0x190ea03a7  libcommonCrypto.dylib (600035) <3B110564-5278-3CB0-85F1-2CE8431FF935> /usr/lib/system/libcommonCrypto.dylib
       0x190ea1000 -        0x190eaaca3  libunwind.dylib (2100.2) <05FD0014-55B1-3B8A-A6BA-6C7A389C4123> /usr/lib/system/libunwind.dylib
       0x190eb3000 -        0x190ebdbef  libcopyfile.dylib (240.160.2.0.1) <D0009B8A-8ECC-3D56-9206-7E1839707F93> /usr/lib/system/libcopyfile.dylib
       0x190ebe000 -        0x190ec1987  libcompiler_rt.dylib (103.3) <6FB345CA-7F5C-3263-A23F-143F7539FD8A> /usr/lib/system/libcompiler_rt.dylib
       0x190ec2000 -        0x190ec678b  libsystem_collections.dylib (1752.160.4) <C8160BD2-5941-3DC0-BB40-F8C2B8156EC4> /usr/lib/system/libsystem_collections.dylib
       0x190ec7000 -        0x190eca4cf  libsystem_secinit.dylib (168.100.7) <ECABC024-8F02-374A-BB7E-29437CEA2ABD> /usr/lib/system/libsystem_secinit.dylib
       0x190ecb000 -        0x190ecdbf7  libremovefile.dylib (85.100.6) <7460B5AE-469A-36A0-A7EC-6C7D69628E86> /usr/lib/system/libremovefile.dylib
       0x190ece000 -        0x190ecef27  libkeymgr.dylib (31) <7E863FCA-F3FF-32C7-8A8C-F983E946AFC3> /usr/lib/system/libkeymgr.dylib
       0x190ecf000 -        0x190ed7e37  libsystem_dnssd.dylib (2881.160.4) <305F4398-E688-3384-B351-02D865EC8A04> /usr/lib/system/libsystem_dnssd.dylib
       0x190ed8000 -        0x190edd09b  libcache.dylib (95) <9CD7B1E1-3E47-339C-A193-2392E3E0ED23> /usr/lib/system/libcache.dylib
       0x190ede000 -        0x190edfce3  libSystem.B.dylib (1356) <4FED5EE2-5D3E-35B1-A170-9859C4B683BB> /usr/lib/libSystem.B.dylib
       0x284ea1000 -        0x284ea8349  libRosetta.dylib (367.9) <0C7397C6-D747-31F2-8BC1-4096213BDE5C> /usr/lib/libRosetta.dylib
       0x286ab4000 -        0x286ab7a4b  libsystem_darwindirectory.dylib (122) <971A4F65-493D-39F3-846D-0D33FA2769FD> /usr/lib/system/libsystem_darwindirectory.dylib
       0x286ab8000 -        0x286ac239b  libsystem_eligibility.dylib (319.160.17) <750CA446-92EA-3A56-9A7B-CC0841686C50> /usr/lib/system/libsystem_eligibility.dylib
       0x286ac3000 -        0x286aca88b  libsystem_sanitizers.dylib (26.1) <D88EC709-9AA8-3083-B22B-D3CB39678D71> /usr/lib/system/libsystem_sanitizers.dylib
       0x286acb000 -        0x286acbbb7  libsystem_trial.dylib (474.2.18.2) <7194FF5B-A6C5-3D67-B00A-90209F10D603> /usr/lib/system/libsystem_trial.dylib

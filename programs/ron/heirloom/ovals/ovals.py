#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
OVALS v0.5.1 - build hook.  Writes ovals_pkg.vhd next to this file (pure python, no imports beyond math/os).

Fitted to the photo WIN_20231003_23_01_50 (see .heirloom_work/rb_ovals/notes.md, geo3.json):
  a horizontal triangle (period 1513.9 px) folded at m = 255.3 px and again at L(y), keyed against a
  rectified vertical sine M(y) = 127.1 |sin(pi (y - 255.6) / 525.6)|^0.816: four vesica lenses per period
  (outer pair +-(m + L), inner pair +-(m - L): the double oval), per-strand offsets, G edges bowing
  1.047 x as far as the V edges and offset by dl(y) = 24.4 - 16.8 t.  Q = max_j (h_j - |w - c_j|), the union of
  the four lenses (continuous: the inner pair overlaps into the double oval with a crease, no seam).

Package contents:
  C_OV_PY0/PU0/PV0, C_OV_PY1/PU1/PV1  6 x 1024 x 8  palette, hardware convention (U register = Cr,
                 V register = Cb), Y/U/V >> 2.  Both sides are read at one address and blended (b/16) near every
                 side flip.  address = bank * 512 + (Q px + 320 clamped 0..511).  side 0 (PY0..) = the lens's
                 left (V) edge palette, 1 = its right (G) edge.  bank: inside a lens = stripe parity; outside
                 with Q >= -150 px = 1 between lens columns (diamonds), 0 the ground fringe; Q < -150 = stripe
                 parity (pink ground stripes).  Medians of the photo along Q (template rows for the lens
                 interiors and the diamonds), ring-sharpened and region-mean calibrated, then cream / white
                 rings, thin dark lines and a cream core added to the interiors, diamonds and fringe, the two
                 sides converging inside from Q 62 (lut17d.npy).  Luma pre-scaled 16/13 for the output 13/16,
                 kneed 860..1100 -> 860..940.
  C_OV_SIN       1024 x 8  255 |sin(pi (i + 0.5) / 1024)|^0.816      the lens-row bulge profile
  C_OV_EXP       128 x 12  1024 * 2^((8 i + 4 - 512) / 512)          knob curves (0.5 .. 2)
  C_OV_KAP       128 x 4   glow weight per (side, Q >> 3 px): how far the bottom glow whitens each band
  C_KPAL         512 x 16  K5 Palette steps 2..9 (v0.7.0, the shared kpal_snippet, post13)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

PAL_HEX = (
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89089d88f88d88d88d88a84db8885d68685d78085d77c85d77a84d77984d77984d87884d87884d877'
    '84d87684d87683d87583d87483d87383d97183d97082d96f82d96d82d96c82d96b82d96b82d96b83d96a83d96a83d96a84d86985d86885d76786d765'
    '88d66389d5618bd55e8cd45b8ed35890d25492d15193d04d95cf4995cf4687c54b79bc526ab25b79bb5289c24999c93f99c63f9bc43e9ec13da2be40'
    'a7ba44acb649b2b34db8b052bdad57c1ab5cc9a761d0a364d6a165d89e66da9c67db9967dc9767dd9567de9367df9167e18f68df8f67de8f66dc8f65'
    'da8e64d98d63d78c62d38b62ce8b61c98b5fc58d5dc18f5ac19257c19554c29751c39a4ec49c4bc59e48c5a045aca24b93a35279a45b92a651aaa947'
    'c1ad3dc0af3dbeb23dbcb53ebab83eb8ba3db6bd3cb4be3cb3bf3bb2bf3ab1be3ab0bb3aafb83bafb43caeb03ea6b142a6ac45a5a648a4a04ba29a4e'
    'a094519e8f549d89579a845a987f5c957b5d92765f9072608d6e618a6a62876562846161805e617c5b6078595f75585e71585d6e595c6b5a5c685b5c'
    '665c5d655e5e63606061626360646760666c606772606879616a81616b88616d90626e9762709e6372a56475ab6577b16579b6667bb9677ebb6780bd'
    '697ebf6980c06981c06a83c06a84bf6b86be6b87bc6b89ba6b8bb76b8cb46b8eb16b8fad6b91a96b93a66b95a16b979d6a98986a9a946a9c8f6a9d8b'
    '6b9f876ba1836ba3806ca47d6ca67a6da7786da8766eaa736eab716fac7070ac6f71ad6f72ae7074ae7075af7277af737aac767cad787dad7b7fad7d'
    '81ad8083ad8384ad8685ad8986ac8c87ac8e87ab9187aa9487aa9887aa9b87aa9d88ac9f8aada18db0a191b1a095b39f9bb39da1b39ba7b399adb396'
    'b2b393b7b38fbbb48ac0b384c3b37ec5b378c5b372c4b46bc1b564beb65cbbb854a5c54aa4c745a3c840a3c73d9dc3418fbb4880b45071ae5983b34f'
    '97b746abbb3eb6bd3cb8bb40baba45bcb94bbeb851c1b658c2b35ec3b065c3ac6bc4a96fc9a472cfa173d49e73d79b73d99972da9670dc946ede926d'
    'df916bdd936adb9667d99963d79d5ed1a257cca84fc6ae47c1b43fbbba39baba38b9bb37b9bb37b9bb37babb37bbba36bcb936bdb837beb639beb33d'
    'beb042bdac48a5a8548da55e76a3648ca264a2a164b6a065b4a166b2a266b0a465aea763adaa60b1ac5db5ac5abaac58c0ab56c6aa56cda756d5a457'
    'd8a258da9f5adb9d5cdb9c5cdb9d5cdb9d5cdb9d5cdb9d5cdb9c5ddb9c5ddb9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5d'
    'da9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5d'
    'da9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5d80d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87081d87082d76e'
    '84d66b87d4678bd66291ca6197c7529bc5479ec340a1c23ca4c03aa6be39a8bd38a9bc38a9bc38a9bc38a9bc38a8bc38a8bc38a9bb3aaaba3dacb842'
    'afb647b2b54db5b353b8b259bab15fbdb062c0af65c2ae66c4ae66c6ad66c6ad66c6ad66c5ac65c3aa66c0a766bca367b89e69b3996baf946dac906f'
    'aa8f72ab8f73ad9174af9475b29775b59a75b89c76ba9e76ab9f759aa07389a17077a26d88a46a97a764a5ac59b2b34aaeb73fabba37abbb37aabc37'
    'aabb37aaba37abb937abb737acb636b5b13bbeac3fc6a844cea449d6a04ed99c53dc9958de955ddc9a58d99f53d5a44ecbab4ac1b347b5ba43a9c140'
    '9dc93d9cca3e9acc3f99ce3f97cf4096d04195d04195d04196d04198ce3f9ccc3ea0ca3c9cc14589b15472a6608da15fa79463b5856cb57975b56f7d'
    'b36784b26189b05d8cae5a8dac588da9578ba55689965f79925e778f5c758b5b7287596f83586d7f566a7b54687853667453647152626d52606b525f'
    '68535d65545c63555c61565c5f585c5e595c5d5b5d5b5c5e5a5e5f59606159616459636859646c5965715a66775a677e5b69845c6a8a5d6b915e6c97'
    '5f6e9d606fa26171a76272ab6373b06474b46576b76677ba6778bc677abe687bbf687cc1687fbf6880bf6982bf6984bf6a85be6a87bd6a88bb6b8ab9'
    '6b8bb66b8db36b8eb06c90ac6c92a86c93a46c95a06b969b6b98976b99936b9b8e6b9c8a6c9e866ca0826ca17f6da27c6da47a6da5786ea6766ea674'
    '6fa7726fa87070a96f71aa6f72ab6f74ac6f75ac7076ad7179aa747aab767cab797dac7b7fac7e80ad8081ad8283ae8585af8888af8b8ab08f8db093'
    '8fb19892b19d95b2a398b2aa9ab1b19db1b89db2bc9db3bc9db4bc9cb5bc9ab6bd98b7be95b8bf92b8c18ebac38cbac17db5ab70b28f64ad7b70b57c'
    '7dbf768dc86a90c85d85cf4f86ce4888cd4789cd468acd4689ce4688cf4786cf4884d0498dca4d96c352a1bb56acb45ab8ae5ec5a762d1a167d89c6a'
    'dc976bd9996ed79b71cf9b75c69b79be997db69881ae9585a693879e92899f9287a19483a3977fa59c79a7a173a9a76dabad67adb362afb85db1bc58'
    'b1bf53a9bd5297b75585b25974ac5e87b1589bb553b1b850bfb850c2b453c6b057c9ac5acda85ccfa45fd1a061d39e64d49c65d59b66d59b66d69c65'
    'd79d63d79f61d7a25ed7a45bd7a558d8a556d8a555d9a455daa255daa156db9f57db9e59dc9c5bdd9a5dde9860de9762de9763de9764de9664de9664'
    'de9664de9664de9664de9764de9764de9764de9764de9764de9764de9764de9764de9764de9764de9763de9763de9763de9763de9763de9763de9763'
    'de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763'
    'de9763de9763de9763de976389d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d891'
    '89d89189d89189d89189d89189d89189d89189d89189d89189d89189d89189d89089d88f89d78e89d78c85da8a87d58b88d58688d58389d58189d581'
    '89d58089d57f89d57f89d57e89d57d89d57c89d57b8ad47a8ad4798bd4788bd4768cd3758dd3738ed2728fd17190d17090d17091d07091d07192d071'
    '93cf7194cf7194ce7195ce7296ce7296cd7197cd7198cc7199cc719acb709aca709bca6f9cc96f9cc96e8cc16c7cb86b6cb06a7db8698dc0679fc764'
    '9fc762a0c760a0c65ea1c65ba2c55aa3c558a4c556a5c555a5c554a6c553adc154b3bd55b9b956bfb558c6b259ccae5ad2aa5cd7a65ed9a260db9e62'
    'dd9a64db9e63d9a262d7a662d2aa62cdad63c9af66c4b169bfb26ebab174b4af7caeaa84aea38aaf9c8fb19593b28e95b48995b58593b7838fa18982'
    '8b917775996e8a956b9e9563b39756b19f4db1a645b1ac3fb1b13cb2b53ab3b73ab4b83bb5b83db6b740b7b543b8b246b9af48b9ac4bbaa84db2ad51'
    'b3aa52b3a853b4a654b4a455b5a256b5a157b59f58b69e59b79d5bb89b5cb9995eb9975fba9560bb9262bc8f62bc8d63bd8a63bd8763bd8563bd8462'
    'be8361be8260be815fbd805fbd7e60bd7d61bd7c62bd7a63bd7865bc7667ba7268b96e69b66969b36468b06066ae5c63ab5860a9565ca75358a55154'
    'a35050a14f4ca050499f51478f534a8f54498f55498f564a90584b91594c915b4e925c50945e53955f5696615998635c9a655f9c67629d69669f6b68'
    'a06c6ba16d6ea36e6fa46f71a57172a57373a77473a97673aa7874ab7a74ad7c73ae7f72af836fb0866cb18969b18c66b19062b1925fb1955cb0985a'
    'b39558b39756b29954b29b52b29d51b1a649b1a848b1aa46b1ac45b2ad43b2ae42b2af41b2b03fb2b03db3b03cb5af3bb8af3abbae3abfac3bc3aa3e'
    'c9a841cea546d4a34ad8a04fd99d52da9b55db9b55da9c56d99e56d8a056d7a254d2a552cda750c9a94cc7ac48afbd44afbf40afc13dafc13ba7be3e'
    '96b84685b24f73ac5886b14f99b646acbb3eb6bd3cb8bb40baba45bcb94bbeb851c1b658c2b35ec3b065c3ac6bc4a96fc9a472cfa173d49e73d79b73'
    'd99972da9670dc946ede926ddf916bdd936adb9667d99963d79d5ed1a257cca84fc6ae47c1b43fbbba39baba38b9bb37b9bb37b9bb37babb37bbba36'
    'bcb936bdb837beb639beb33dbeb042bdac48a5a8548da55e76a3648ca264a2a164b6a065b4a166b2a266b0a465aea763adaa60b1ac5db5ac5abaac58'
    'c0ab56c6aa56cda756d5a457d8a258da9f5adb9d5cdb9c5cdb9d5cdb9d5cdb9d5cdb9d5cdb9c5ddb9c5ddb9c5dda9c5dda9c5dda9c5dda9c5dda9c5d'
    'da9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5d'
    'da9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5dda9c5d80d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d87080d870'
    '80d87080d87081d77082d77084d66f87d46e8dd56f98c67f9fc27ea4bf7da6be7da8bd7caabc7bacbb79adba78adba76adba75adba73acbb71abbb6f'
    'aabc6daabd6aa9bd66a8be62a6bf5ea5c05aa3c257a1c3549fc4519ec54f9dc64d9dc64b9cc7499cc7479cc8459dc8449ec743a1c642a4c541a7c441'
    'aac342acc044adbe47aebb4cafb951b0b656b1b35cb1b061b1ad65b0a969aea46dac9e709b99738b96747c95746e97727a8e7788857d967d83a57689'
    'a87888ab7b85ad7f80ae837ab08871b08e66b0955ab09d4eaea542b4aa3dbbac40c2ad46c9ac4bd0aa51d7a656d9a15bdc9c5fd9a35cd2a958c8af54'
    'bfb550b6ba4baebf47a7c3419fc63ca1c43ca1c23ba1c03ba0be3c9ebc3d9cbb3e9bba3e9abb3f99bc3f9abd3f9bbe3e92bb4380b44e6dac5a84b34d'
    '9cba3faabc37adba37b1b63eb5b247b9ac50bca65bbf9e66c09770c18f79c28881b68d76b5867ab3807eb27b81b17782b07383af7084ae6d85ae6b85'
    'ad6a85ad6a84ad6983ad6982ad6a81ad6b80ad6c7fad6d7eac6d7ead6e7ead6e7ead6e7dad6d7dac6b7caa687ca8647ca6607ca45b7ca1577b9f537a'
    '9d50789b4d759a4b72984a6f97496b95486794486292475e91465a9046568f46528e464f8d454c8d454a8d45488d47488d3c478d3d488d3d498e3d4a'
    '8f3e4c903f4f91415292425493445895455b96475f9849629a4b669c4d6b9d4e6f9e5073a05276a1537aa2557ca4577ea55880a65a81a75c83a85e84'
    'a96085aa6385ab6684ac6882ad6b7fae6e7daf717ab07478b17675b17972b27c6fb27e6db77c6bb77e68b78066b78264b78463b97e66b98064b98262'
    'b88360b8855eb9865cb9885ab98959b88a57b88c57b78d57b68e57b58e58b38f5ab28e5bb08d5cad8b5caa885ca7845ba48058a27d53a17a4da07a48'
    '8f834c7e8d546e965d819154948f4ba79041a7973f94a94393b04292b64390bc448dc1458bc64688c94785cc4982cd4a8cc84e95c253a1bb56acb45a'
    'b8ae5ec5a762d1a167d89c6adc976bd9996ed79b71cf9b75c69b79be997db69881ae9585a693879e92899f9287a19483a3977fa59c79a7a173a9a76d'
    'abad67adb362afb85db1bc58b1bf53a9bd5297b75585b25974ac5e87b1589bb553b1b850bfb850c2b453c6b057c9ac5acda85ccfa45fd1a061d39e64'
    'd49c65d59b66d59b66d69c65d79d63d79f61d7a25ed7a45bd7a558d8a556d8a555d9a455daa255daa156db9f57db9e59dc9c5bdd9a5dde9860de9762'
    'de9763de9764de9664de9664de9664de9664de9664de9764de9764de9764de9764de9764de9764de9764de9764de9764de9764de9763de9763de9763'
    'de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763de9763'
    'de9763de9763de9763de9763de9763de9763de9763de9763'
)
KAP = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 4, 2, 2, 3, 9, 12, 8, 6, 9, 13, 13, 12, 7, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 4, 7, 9, 10, 10, 10, 13, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 5, 5, 4, 3, 6, 9, 9, 7, 6, 9, 13, 15, 15, 15, 15, 13, 9, 3, 3, 9, 14, 15, 15, 13, 11, 11, 14, 15, 15, 13, 11, 11, 13, 15, 15, 15, 15, 15, 15, 15]


# --- K5 Palette (Heirloom uniform controls, 2026-12) -------------------------------------------------------------
# Master copy: .heirloom_work/uniformity/palette/kpal_snippet.py.  Paste it into a program's build hook unchanged
# (the program folder stays self-contained) and emit kpal_vhdl(post13) into its package.
#
# K5 has 10 steps (2026-12-14: Ocean and Gold added as steps 9 and 10): 0 Photo, 1 the program's own second
# palette, 2..9 recolour the finished picture from eight of the Kinetic set's shared palettes
# (.kinetic_work/tools/kpalette.py).  Each palette gives two ramps sorted by luma: ground -> A -> accent and
# ground -> B -> accent; the ramp whose middle colour is the warmer (higher Cr) serves pixels whose U register
# (= Cr on the hardware) is >= 512, the other the rest, so areas that differ only in hue stay apart.
# Address = slot (3 bits) & warm (1) & band (5); slot = step mod 8 (steps 2..7 in slots 2..7, steps 8 and 9 in
# the slots 0 and 1 that Photo and the own palette never read); band = 1.25 (Y - 64) / 32, the lightest colour
# from band 27.  Word = Y / 16 (6 bits) & U / 32 (5) & V / 32 (5): neutral chroma 512 = 16 x 32 exactly.
# post13: the program scales luma 13/16 toward black after this point (store the palette's luma as is); else
# store it pre-scaled so the colours come out the same.
KPAL = [  # label, ground, A, B, accent (sRGB) -- in knob order, steps 2..9
    ("Vega",   "#0B1E5B", "#1BB5E8", "#D81E8C", "#F5D90A"),
    ("Ultra",  "#0D0221", "#7B2CBF", "#E0AAFF", "#3CF2C0"),
    ("Moss",   "#0F2A1D", "#7FB069", "#E6F0A3", "#F18F01"),
    ("Mint",   "#F7F3E9", "#2EC4B6", "#FF6B6B", "#1D3557"),
    ("Terra",  "#2B1A12", "#C8553D", "#F2D0A4", "#588B8B"),
    ("Ember",  "#1A0A00", "#FF4500", "#FFB347", "#8C1C13"),
    ("Ocean",  "#03045E", "#0096C7", "#90E0EF", "#F4F1DE"),
    ("Gold",   "#0A0A0A", "#D4A017", "#F6E7B0", "#7A5C00"),
]
KPAL_TOP = 27


def kpal_hw10(h):
    """sRGB hex -> (y, u = Cr, v = Cb) 10-bit, BT.601, Y = 64 + 876 y (the hardware convention)."""
    h = h.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return (64 + y * 876, 512 + (r - y) / 1.402 * 896, 512 + (b - y) / 1.772 * 896)


def kpal_ramp(i, post13):
    """64 words of palette i: warm (1 bit) & band (5 bits)."""
    words = [0] * 64
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a
    for warm, mid in ((1, a), (0, b)):
        st = sorted([g, mid, acc], key=lambda c: c[0])
        for band in range(32):
            t = 2.0 * min(1.0, band / float(KPAL_TOP))
            k = 0 if t < 1.0 else 1
            f = t - k
            y, cu, cv = [st[k][j] + (st[k + 1][j] - st[k][j]) * f for j in range(3)]
            if not post13:
                y = 64 + (y - 64) * 13.0 / 16.0
            qy = max(0, min(63, int(round(y / 16.0))))
            qu = max(0, min(31, int(round(cu / 32.0))))
            qv = max(0, min(31, int(round(cv / 32.0))))
            words[(warm << 5) | band] = (qy << 10) | (qu << 5) | qv
    return words


def kpal_words(post13):
    """512 words: palette i (step i + 2) in slot (i + 2) mod 8."""
    words = [0] * 512
    for i in range(len(KPAL)):
        s = (i + 2) % 8
        words[s << 6:(s + 1) << 6] = kpal_ramp(i, post13)
    return words


def kpal_vhdl(post13):
    """VHDL lines for the package: type t_kpal and constant C_KPAL (512 x 16)."""
    w = kpal_words(post13)
    lines = ['    -- K5 Palette steps 3..10 (%s): slot (step mod 8) & warm & band -> Y/16, U/32, V/32'
             % ', '.join(p[0] for p in KPAL),
             '    type t_kpal is array (0 to 511) of std_logic_vector(15 downto 0);',
             '    constant C_KPAL : t_kpal := (']
    for r in range(0, 512, 12):
        row = ', '.join('x"%04X"' % v for v in w[r:r + 12])
        lines.append('        ' + row + (',' if r + 12 < 512 else ''))
    lines.append('    );')
    return lines
# --- end K5 Palette ------------------------------------------------------------------------------------------------


def main():
    hx = ''.join(PAL_HEX)
    n = len(hx) // 6
    assert n == 2048, n
    pal = [(int(hx[6 * i:6 * i + 2], 16), int(hx[6 * i + 2:6 * i + 4], 16), int(hx[6 * i + 4:6 * i + 6], 16)) for i in range(n)]
    sinr = [int(round(255 * abs(math.sin(math.pi * (i + 0.5) / 1024)) ** 0.816)) for i in range(1024)]
    expt = [int(round(1024 * 2.0 ** ((i * 8 + 4 - 512) / 512.0))) for i in range(128)]
    out = []
    out.append('-- Generated by ovals.py -- do not edit.')
    out.append('library ieee;')
    out.append('use ieee.std_logic_1164.all;')
    out.append('use ieee.numeric_std.all;')
    out.append('package ovals_pkg is')
    out.append('    type t_ov_rom8 is array (0 to 1023) of std_logic_vector(7 downto 0);')
    out.append('    type t_ov_sin is array (0 to 1023) of std_logic_vector(7 downto 0);')
    out.append('    type t_ov_exp is array (0 to 127) of unsigned(11 downto 0);')
    out.append('    type t_ov_kap is array (0 to 127) of unsigned(3 downto 0);')
    for sd in (0, 1):
        for nm, ch in (('C_OV_PY', 0), ('C_OV_PU', 1), ('C_OV_PV', 2)):
            out.append('    constant %s%d : t_ov_rom8 := (' % (nm, sd))
            vals = ['x"%02X"' % pal[sd * 1024 + i][ch] for i in range(1024)]
            for k in range(0, 1024, 16):
                out.append('        ' + ', '.join(vals[k:k + 16]) + (',' if k + 16 < 1024 else ''))
            out.append('    );')
    out.append('    constant C_OV_SIN : t_ov_sin := (')
    vals = ['x"%02X"' % v for v in sinr]
    for k in range(0, 1024, 16):
        out.append('        ' + ', '.join(vals[k:k + 16]) + (',' if k + 16 < 1024 else ''))
    out.append('    );')
    out.append('    constant C_OV_EXP : t_ov_exp := (')
    vals = ['to_unsigned(%d, 12)' % min(v, 4095) for v in expt]
    for k in range(0, 128, 8):
        out.append('        ' + ', '.join(vals[k:k + 8]) + (',' if k + 8 < 128 else ''))
    out.append('    );')
    out.append('    constant C_OV_KAP : t_ov_kap := (')
    vals = ['to_unsigned(%d, 4)' % v for v in KAP]
    for k in range(0, 128, 8):
        out.append('        ' + ', '.join(vals[k:k + 8]) + (',' if k + 8 < 128 else ''))
    out.append('    );')
    out.extend(kpal_vhdl(True))   # the output conditioning scales luma 13/16 after the palette stage
    out.append('end package ovals_pkg;')
    with open(os.path.join(HERE, 'ovals_pkg.vhd'), 'w') as f:
        f.write('\n'.join(out) + '\n')


if __name__ == '__main__':
    main()

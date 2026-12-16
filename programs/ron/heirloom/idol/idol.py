#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
IDOL v0.7.0 (uniform Heirloom controls) - build hook.  Emits idol_pkg.vhd (pure Python, no dependencies).

The tables were fitted to the source photo (WIN_20230515_23_14_37) in .heirloom_work/rb_idol
(pal_fit.py, gfit.py, quant.py, mkpy.py) and are carried here as data:

  SCENE   96 x 128 cells (20 virtual px x 4.375 virtual rows) of the photo's top half, rows -40 .. 520
          (the bottom 40 rows of the picture fold back past the top): a 4-bit code per cell, 0..14 =
          one of 15 colourizer phases (LEV, 256 = one palette cycle), 15 = the flat yellow key.
          Emitted as 4 banks (row parity, column parity) x 3 blocks of 1024 x 4: entry
          (cb mod 16) * 64 + rb holds cell (2 rb + row parity, 2 cb + column parity), block = cb / 16.
  BUSY    48 x 32 cells (40 px x 17.5 rows) of the streak level 0..3, address row * 48 + col.
  PAL     the 256-entry cyclic palette (yellow, orange, peach, cream, pale, grey, light blue, blue,
          navy, dark brown, dark red, red, orange) fitted to the photo by a cyclic self-organising map;
          8-bit Y, U, V in the hardware convention (U = Cr, V = Cb), luma pre-boosted 16/13 with a
          knee at 860 so the output luma scale (white ~777) lands the photo's levels.
  YEL     the key fill (photo yellow 239,243,0), same convention.
  PAL2    v0.6.0 S9 Palette = Rainbow: the photo palette's luma profile mixed with the hue's own luma, the hue
          running once round the wheel on the photo's anchors (yellow at 0, blue at 0.5, red at 0.84), chroma
          at 0.95 of the gamut (.heirloom_work/rb_idol/p2/mkpal2.py).  The palette ROMs hold both families:
          address = family * 256 + index.
  BLK     the Rainbow family's key fill: black.
  KPI     v0.7.0 K5 Palette steps 2..9: the shared K5 snippet's words (pasted below unchanged, post13 = True: the
          output scales luma 13/16 after the palette), re-indexed by the colourizer's own palette index so the RTL
          reads them beside the palette ROM (no logic table, no extra latency).  Address = slot (step mod 8) &
          photo-palette group (palette index bits 7..2, 64 groups of 4).  Each group takes the shared word
          (warm, band): warm = the photo palette's U (= Cr) >= 512 there (the photo's own warm / cool sides);
          band = the cycle's tone ramp, linear in cycle position from the photo's yellow (group 0: band 27, the
          ramp's lightest colour) down to the photo's darkest group (44: band 0) and back up to the yellow, so
          every part of the cycle keeps its own colour (a luma-only map flattened the yellow .. cream half, where
          the figure is drawn, into one colour).  The key fill (yellow) uses group 0's word.
"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = (
    "221221555dccccb3dcdadccccbcd313cc8a3ed25555b464a822255d58a8cdd33cbcbd8cd898dcccacdddd89dccddcdddc264064ddcccccc3dccacdcd"
    "cbcd23edc9413c45563a485b721b5555b85cdddddbbc8dcd99bccccbcde6e7cddcddcddddc4cdcdbcccccbc3cdaacdcdc8ddddedc72221565119687c"
    "75215555545cddddd89d6d6ddcbccccccddcadccddddddddcddcdccbccccc9ddd5dccec465ddee4db60262722118888b8313d565603ddddd5c7de5a6"
    "dccccccccddcbcddddddcdddccccccbccccbc8ddd8dddcd655ceede5b20646522318899c7d5055e7021a22c06b99e7a7ecadccccbddcd8dcddcdcddd"
    "cccbcdcccccbcb4ddcd5222245deed35c545565227d8999c8e521894922a22ec47d707dcddadccccb7ead9cd8dcdcdddbe6dccccccbb895ddcc21221"
    "2c45602744556262315999cab2129897cc2a922265d8a12257cdddbca8e6dbad8ccdcccdbdcdadcdcd54a65207d212116a646155a0555a99926dbbba"
    "a5599989813a461255971222cdbce6dbb8e7dbbd8bddccddccdcdcbd7d5575511622e2255d9664588e55998c836d9db9b55999a8b19b594374612122"
    "cc9e799c99dcbbccbccdbacdbcbc8d955105512122222125508995899d649a56454a7a9875599989c55da99599222222ddbdde6c88dbcbccbccccd8d"
    "accb4b55522111112223045555d798999e6d7d7d554888988499998cc55dba8888022222cdaddd3b55dc9ccbccdccbc9945562321221111122054565"
    "55d9999cc55d9a7b64558876855a8988d55cab9998d65122e7cddd4555dc89cbbcddccb946556223122c211255465555adcc9dbbc55d89a645475666"
    "95598989554cbbb9b8d56656e7bddde611dc899dcbdcccba6121403c2121111555563b9998cacbcac55b895554466666a54989565549bbbbb9e6453a"
    "888d3ded03cd889e6cddbccb2223dddde611515555558c8a98cac9b9945883664544446799289655453999bbc9c1878998c93ddddddccda4bdddbccc"
    "2221ddc305536655b38d899957d9a9988458864764434468992785444547889aac6ecd7b89c9555ddddcdce63cdd8cbcd3cddcc236566569c80ad997"
    "55a888876456944466233476bb457644441768898c6e9c9b8ca9855532dccdc712b38abbc3dd3ae5549488a8d6ebd899758876676274745466433477"
    "ca557545444466688947dc999caa8955507cbdb122dda89ae6d5e3554997988bc7cd8898457666644375444467432667cb5566344442447678508ba8"
    "bbba9889648cddd222dd3aa9997bb55b5a898bbbb7079974446634334474546667433678cb555742444334446714547a899caa98969c7eb2222c133a"
    "9998a7897cb8cbbbb5598567344342433565475777433678cb5566442673232526154647a89bbbb9989b8955222ddd16889888899c8cbbbb94575664"
    "434243444795887777432668cb55664426666243334446656a5c9caba9aa8979222ddddd88888899bc708c9a615766344424366668a8888878234468"
    "cb556644466666661455465646499aaabbb9989899aa3dd19998d6eac8c99a88634444435444477779a898a979234548cb5566444466777653955465"
    "44469898bbb7a998988c404698c7cd8db998898754444434473767978a7989a879234458cb55964545677798668b445645e669689a91099999b89464"
    "11e70999c89888674554445457576898aa79899879233749cb355744446778a877aa884554444746797299999bba8949999999999888767545534444"
    "77777889b87b8a8a87424679ca2566633576789987a798a554524465785499999cbaa8889999999888766744355e45588877899aa94c898a98504679"
    "bc4656642667789a9a9797998583052456459899d99baa9899998988876664432b9555a89b7999b9b514a89989513679cb455654568677abab94a798"
    "98864223423c87953b5acab998989998566444334a756898aaa8baaa94e14b888a604688ca3a8555598777ba9a42989799b86562232ab8955524bbcb"
    "889899a5473542435966759888babaa874d6db888a813687d8499656189777baa7418998a899776562998a8b55547bab98895b55535324358976765d"
    "76baaa977336d9978a813687b559896039a778aa973e6cd6d97b77767699817b5564599a955998dc2332526788879555568a8977734ad8979a912678"
    "9559889849a879ab871e5ec3b638b8978799853136d646889939d7cb3244366897979955437987776326b887998126695547999a4a8979ab771e4643"
    "6444caa89a97857958aa26579999c4a20536677aa67b9955e36877766343988898a1367664599499988a7aaa7600044273e48c9bab869879697a5044"
    "a7d521554476778b963b3544106777666235597887a2267562985599877a7baa76e004340ee3789a987359888869804250550545476777aa84435544"
    "00376666443558888891648612995599887a9aaa640e5001eff077797753455a5967a6449895559578758aa872255554e03542624435588898d55585"
    "139955c8a87a889543e011000ff01817443345554847a86697a5589788559aa7624655400e34354443455878aac95596059956d7b77a795543ff10ff"
    "ffff0007040d45555444a8878798887798898b97424764600000426343459888bb895597157a63399779795541ff01effffff0100001075464445a88"
    "87977876a8998b86233775600f0e2574443a7889c9d8559404779999887898a540ff00ffffffff0100f00734443453a987877888b87baa744d476301"
    "fff01776444888889c9d5583c47589988958988840ff00fffffffff1ffff03555500434b87887889a84a897411e66010fff01776737778988cba9394"
    "d4658999886627773dff10ffffffffffffff0e1111e1d43888798898b748887310006000fff01776666858988caa83a502658899887647773dff10ff"
    "ffffffffffffff0e00ff004799889998b55878731e1e6e1ffff03697766758999ca964a81265a899987747773dff10fffffffffffffffff000fffe37"
    "55a8a9a7c55877630f052e1fff0047a7766854999ca726c94047a899997768773dffffffffffffffffffffffffffff35555a9a33b45877630f143e1f"
    "ffe448b8875746e89983e7d9824899899a7887975d0fffffffffffffffffffffffffff04555c0815a36777630f051011f0036ab9976755ea89715ccb"
    "7e5899899b8a79a86eefffffffffffffffffffffffffffe455d99555945777530f010001e0267baab884505649314bbbab27c9799aaaaaa972efffff"
    "fffffffffffffffffffffff19999a55594476744eff000010e478baaa889116457237b8bcb29c8889a9aabb975efeefffffffffffffffffffffffff0"
    "9b99955584476644effff001ee679a898a8907c645558d89a817d8988ba9aaaa76e0eeffffffffffffffffffffffffff5539955774376453efff0011"
    "e178aa787b7e89999b37da879805d89999a799aa87eeeeffffffffffffffffffffffffff5559874674274543ef000001e379a97779c45498a54cb984"
    "9405999899a7879aa7eeeeffffffffffffffffffffffffff5559674674454441eff11066459aa87769d4588962bc9856450499997992678aa7eeeeff"
    "ffffffffffffffffffffffff55555654730e3401eff0455746ba989749c5688992bb7a5512255ad855925789b7ee2dffffffffffffffffffffffffff"
    "5756555444e10111ff00454646ba899618d5589992a989a2222547cc56e13699b7d02eefffffffffffffffffffffffff5746555454e10100ff004749"
    "59a9789316d97a3a81998522c22658cd55523589ab5461dfffffffffffffffffffffffff55545054502e01e0ffe0667989a8796114a555499d985622"
    "dec457db94441488ab8472deffffffffffffffffffffffff545551043302e1e00f146678aaa7764114755c7cbba7552deecc499b986523779a84640d"
    "ffffffffffffffffffffffff254523005e2eeff01d26678aaa977521136558bbbb85603d14cda99ca87622678b85662defffffffffffffffffffffff"
    "226e331102eefff02e4777aaba77641260649bcaba8613dd3118179ca87741577a97654eefffffffffffffffffffffff205110102eeffff11147779b"
    "aa7852127128abab998212c2321664ccaa8751377aa78642dfffffffffffffffffffffff21110ded1effff01403777aaa977511474198caa89613dd3"
    "2222046bca97623678a787511fffffffffffffffffffffff2112deeeeeffff03413778aaa776211675298cba8842ed3071220457daa8740578a89763"
    "1effffffffffffffffffffff21eeeeeefffffe1351577aaa978411468608ab9a7822dd256213e556dab8752377a897742effffffffffffffffffffff"
    "deeefffffffffe3361789aaa7871216785589ba8872ddd5556126555bcaa762267a887744dffffffffffffffffffffffd0eeeefffffff1156579abaa"
    "78511377955d8b89852dd25555e645558caa874066a8877541ffffffffffffffffffffffdfefffffffffe136648a9aa878221687a7e8aa8975dd2255"
    "bb1555558cbb87524698886641efffffffffffffffffffffdfffffffffffe327646a8aa878222587a6e9aa8946ed22659d2552269dbb975236a88876"
    "41efffffffffffffffffffffffffffffffffe1367e799aa88a221457a5e999997cdd13d49ec2122599da97424698a98740ffffffffffffffffffffff"
    "ffffffffffffe13650499999aa311457a629999999ddd25554a22214a8d98645378ab9460effffffffffffffffffffffffffffffffffe1364c399988"
    "9b511467a3aa998899ddd25555c2222655e9865447a54373eeffffffffffffffffffffffffffffffffffe126529999889a512557949c8988a8ddd255"
    "50a2211656e7965647956d66eeffffffffffffffffffffffffffffffffff01445d5abb98aa721568659c8a555dced3556ea221155538966067955c54"
    "eeffffffffffffffffffffffffffffffffff01354d5ab98988971567557d89555ea221555ea22115555586416794cb55d0ffffffffffffffffffffff"
    "ffffffffffff01352d39d99888971466565999555dd71146edcc3115554645516887ba55eeffffffffffffffffffffffffffffffffff01153d02e998"
    "88984175474a80555dd912222dcdc316556454517977e855efffffffffffffffffffffffffffffffffff01041e02898878a85164548a8d5562bc5d32"
    "1dcc3125554452137a85d956eeffffffffffffffffffffffffffffffffffe1101e22d89878aa8071169d7e7223c8cd211d922166226351138a745c54"
    "defffffffffffffffffffffffffffffffffff1110e29999878aa813118999a422229cdd25d812222226464049b65555deeffffffffffffffffffffff"
    "fffffffffffff010ef2999a98799a214499999c2222acdd06d95222222857514ab55555d0ffffffffffffffffffffffffffffffffffff100ef07e7c9"
    "779a9215498a8cd9a326ccd07d88222225878705ba64555deffffffffffffffffffffffffffffffffffff00e0f11744a778ba2166894c7e722128dde"
    "bc802219e7789816ba74c55deffffffffffffffffffffffffffffffffffff00fff030899878b92166955c43222155dddbc9b217da3888817a977c552"
    "cffffffffffffffffffffffffffffffffffff00fff44555b777c81166955dbb222146dddbc9ce6465588a927b974c55d0fffffffffffffffffffffff"
    "fffffffffffff00ffe45c7d87789a2167955da8222164eddbc9d72555596d526b975555d2efffffffffffffffffffffffffffffffffff00ffe18c8a9"
    "8798922959562a62111562ddbc8d822164945507a9755b123cfffffffffffffffffffffffffffffffffff000ff0633c887a70cb95974b45121163bed"
    "bc8b1222556559d7aa7498a50efffffffffffffffffffffffffffffffffff0000f03b46977a7dc464898bbd22123bdddbc8d2222a37568e8aa84a899"
    "4c0e01fffffffffffffffffffffffffffffff1000f016d69778a555545998b22213ccdcd6d7a2217055578e6ca88989921e011dfffffffffffffffff"
    "ffffffffffff01111e02255a66a21443355adc3bc31cec3c3bd62255565588307a87989940e14330ffffffffffffffffffffffffffff104400389999"
    "58813453174bdc3b22cdd122dd9eb6555c55876078b7888980d36634efffffffffffffffffffffffffffe4342e59c999689134715464a56213ced161"
    "ddabb222c555a78417b97789801577440fffffffffffffffffffffffffff03343e4ab998796244663655d55056cdd455ddca0222a55ab97803ca8888"
    "a70777734efffffffffffffffffffffffff004344d53e8979a6036666645d85554ced5555ccb2222554caa9741ab58589637777634ffffffffffffff"
    "fffffffffff004344002d5a79a503667655c99555ccdd5555dbc3dd5558ccaa872ac48578977977744effffffffffffffffffffffff0044440119988"
    "a8223676747ca9559add15556dbe5dd45dcabca975ac79578a79a877630ffffffffffffffffffffffff004444e62998698333676945dd955a8dd2555"
    "aeadcddd7c9a9caa84abc4588a9baa77760f0ffffffffffffffffffffff00436605b999788233667955dc455c7ec255a7dbcdcdc5da89bbaa63a205a"
    "89baaa97762e00effffffffffffffffffff00437626c998787233667a511895556dd25599dcd66db39978acba9556455a8a9aaa8773d510fffffffff"
    "fffffffffff00437735a999876243667b419989555dd155d8cda5555559588bbab46645447989baa7752400ffffffffffffffffffff004377458a998"
    "96034466c609989555dd307dbcdd55511555789cab35645556978aa9876ed010fffffffffffffffffff0043775489997a7e34467b70899955ddd25cd"
    "acdca6e2221567cbbc536646469779a897714301effffffffffffffffff004377648998885134468b93999955dde55dbccddc5711221759dad547663"
    "437778aaa874443e1ffffffffffffffffff01437767a9a8885334468b8999895660155dbcbddd55221214589bc945754437677aaaa766434e0ffffff"
    "fffffffffffe4347768caa8775244768c889989511146bcbcbddcd52212e44689c9556444446778baa8677443effffffffffffffff003447768ba987"
    "75234779c889999222155dbccbddcd72212d33668ca5555444447779aa96674430ffffffffffffffff00434776798a8875244779c89a8a5522148dcc"
    "cbdccdb222ede4476da4d56444546778aaa76644410fffffffffffffff00444777588b8875326679c89989552215bcccbcdccbbb31ded24679b4c545"
    "444447779aa7564534e0ffffffffffffff0043677746998875236689b97c74550216dbcbcbdccccc32c4de366998db96544236778aa7456353e1ffff"
    "ffffffffff004367766b897875236789c81656502128dbcbbcdddcdc22e31d2468a7db89752325778aa8746745e1efffffffffffff004367749c9978"
    "85236689c80562a22129cccc7cddcdcd72132d14588ecd556451446779a6b77664e10fffffffffffff004367749b98879603678cbb055181222accbd"
    "5dddcccdbe232de266ce6db55451326778a7997663d11fffffffffffff0143777403798897e3678cac2642a2222bccca5cddbcccddd32ed245459bb8"
    "5571324777b4aa4664d01effffffffffffe4336773255977980367acab2703b22a2adcbc4cddbccccdc212de4555d8995560322677a54e6461e01eff"
    "ffffffffffe34477733558878a1367cbbc2222b22a32acc98cddcbdcdcc212dd36e5899a54a2132577a5e6c546e02dffffffffffffe3447772455978"
    "892368cbbd2222222bd3bbd88ddddbdbddb212dd45e3999998a2131477a37e8956e02eefffffffffffe44477624c7857981449cbbd2222123cddcad7"
    "dddddbdbddb2222d372299999890621477a5bb8982e011dffffffffff0004477626c87759a264ad7cd222113dcdddcd7dcddcdbdcdbe222b2a229999"
    "9892745479879c9892e011eefffffffffe1e3476625d6857cb36498991222122dcddcd98dcddccccbccd217db821499998714555a89798db42e011d0"
    "ffffffffff00446662655765bb36499992222222ccdddc3dcdddcdcbcbcd555dda7e54a997c4546e88a6a8c312e011d0ffffffffff1e437734355684"
    "cb45499992222222cbddddddcdddddcbdbce656eb7e148d997c8183e6b96556182ee12eefffffffff1e33444433557889c5469995112122ddbddcddd"
    "cddddddbdacd222dd8d229da88b818228aa546d550df111efffffffff00444444324a588bc9489d75122112cdbcdcbcadc3adcdbdccb23cecaddccdb"
    "489922128ba78ac622ee051efffffffff0043444333a876acc9479c65122122acccdcccbdc3cdbcd9dbcddddc9ddd8dd659922128c879aca4cee032e"
    "fffffffff0044444342a967daca478c6211222dccccdccccddddcccd5dbcdddec923b8e9557922129b879aa452de032efffffffff10444443425576c"
    "aba378c5111222cdbccdccccddddcccd89ccdddec8222999557922129b879936512d132effffffff010444444435467d9ca47992311222cdcccdcccc"
    "ddddcdcd98ccdddebb22298a557a22219b8789e5411d032e"
)
BUSY = (
    "001000000122000001010000012110000011100000111000101100000111100001221000002220100021201000001100011100000111100001222000"
    "011220000011100000011000111200000122100001210000012110000121100000111100122200000222000001121000011000000121000000120000"
    "111000000100000002100000022100000011100000111000222100000122000001210000012110000122200000321000112200000122000002311000"
    "001220000133200000222000223200000123000001221000002320000012200000112100232100000232000001210000012200100000000000332001"
    "111100000111000000120000002210000000000000011000222200000000000000230000001220000000000000000000233300000000000001222000"
    "012220000000000000000000332200000012000002222000012220000000000000000000121100000011000001221000012210000010000000000000"
    "000000000110000001100000012100000010000000000000000000000100000002010000001200000011000000000000000000000321000002221000"
    "012210000122000000000000000000000223200001221000011120000133000000000000000000000232100001321000001110000032000000000000"
    "000000000133100000221000001220000022000000000000000000000233100001231000002221100022000000000000000000000133100001221010"
    "001110000023200000000000000000000122000002222000011120000012200000000000000000000221000001221000002210000132200000000000"
    "000000000321000002222000011210000012100000000000000000000101000002110000013200000121100000100000000000000212100002121000"
    "012210000132000000210000000000000322100001122000001220000112100000321000000000000322100000111000001021000022210000333000"
    "000000000121000000121000001110000022200000332000000000000321000001120000000220000022100000232000"
)
LEV = [11, 26, 44, 65, 83, 98, 114, 132, 149, 164, 179, 198, 216, 226, 247]
PAL = [[231, 145, 24], [231, 144, 25], [231, 144, 26], [231, 144, 26], [232, 143, 27], [232, 143, 29], [232, 143, 31], [232, 143, 33], [233, 143, 35], [233, 142, 37], [233, 142, 39], [233, 142, 40], [233, 142, 42], [233, 142, 44], [233, 142, 47], [233, 142, 49], [233, 142, 51], [232, 142, 53], [232, 143, 55], [231, 144, 58], [231, 144, 60], [229, 146, 61], [228, 147, 62], [227, 149, 64], [225, 150, 66], [224, 152, 67], [222, 154, 68], [221, 156, 70], [219, 157, 71], [219, 158, 72], [218, 159, 74], [217, 160, 75], [216, 161, 76], [215, 162, 77], [213, 163, 78], [211, 164, 79], [210, 164, 80], [207, 165, 80], [205, 165, 82], [202, 166, 82], [200, 166, 84], [199, 165, 86], [198, 164, 88], [197, 162, 90], [195, 162, 92], [198, 160, 93], [201, 159, 94], [203, 158, 96], [206, 156, 96], [208, 156, 96], [211, 156, 96], [214, 155, 96], [216, 155, 95], [217, 154, 94], [218, 154, 94], [219, 154, 92], [221, 154, 92], [221, 153, 90], [222, 153, 89], [223, 152, 88], [223, 152, 87], [224, 151, 86], [225, 150, 85], [226, 149, 84], [227, 148, 83], [229, 146, 83], [230, 145, 83], [231, 143, 83], [232, 142, 82], [232, 142, 85], [232, 142, 87], [232, 141, 89], [232, 141, 91], [232, 142, 94], [231, 142, 96], [230, 142, 98], [230, 142, 100], [228, 142, 102], [227, 142, 104], [226, 142, 106], [225, 142, 108], [223, 140, 110], [222, 139, 112], [220, 138, 114], [219, 136, 116], [217, 135, 118], [216, 133, 120], [213, 132, 122], [210, 130, 123], [206, 131, 123], [202, 132, 123], [197, 132, 123], [192, 132, 123], [187, 133, 122], [181, 134, 122], [176, 134, 122], [170, 135, 122], [167, 134, 124], [164, 132, 125], [161, 130, 127], [158, 128, 129], [159, 125, 132], [161, 122, 134], [163, 118, 137], [165, 115, 140], [169, 112, 142], [172, 110, 144], [176, 107, 146], [180, 104, 148], [180, 101, 150], [179, 98, 152], [179, 95, 154], [179, 92, 157], [176, 90, 159], [173, 87, 161], [170, 84, 164], [168, 82, 166], [166, 79, 168], [164, 77, 169], [162, 75, 171], [160, 73, 172], [159, 70, 174], [158, 68, 175], [157, 65, 176], [156, 63, 178], [155, 61, 179], [154, 60, 180], [152, 58, 181], [150, 56, 182], [148, 57, 183], [146, 57, 184], [143, 58, 185], [141, 58, 186], [139, 60, 186], [137, 62, 186], [134, 64, 186], [132, 66, 186], [131, 68, 184], [130, 70, 183], [128, 72, 182], [127, 74, 180], [126, 76, 178], [126, 78, 176], [125, 80, 174], [124, 83, 172], [123, 85, 170], [122, 87, 168], [122, 90, 166], [121, 92, 164], [118, 94, 162], [116, 96, 160], [114, 98, 158], [111, 100, 156], [108, 103, 154], [105, 106, 151], [102, 108, 148], [99, 111, 146], [98, 114, 143], [96, 117, 140], [95, 120, 137], [94, 124, 134], [93, 127, 132], [92, 130, 129], [92, 133, 126], [91, 136, 124], [89, 137, 123], [86, 138, 122], [83, 139, 121], [81, 140, 120], [77, 140, 120], [73, 140, 120], [69, 140, 120], [66, 140, 120], [63, 142, 119], [61, 143, 118], [59, 144, 118], [57, 145, 116], [57, 147, 116], [57, 149, 114], [57, 151, 114], [57, 152, 112], [58, 154, 112], [59, 155, 111], [60, 156, 110], [61, 158, 110], [62, 158, 110], [63, 160, 109], [65, 161, 108], [66, 162, 108], [66, 163, 107], [67, 165, 107], [68, 166, 106], [68, 168, 106], [69, 169, 105], [69, 171, 105], [70, 172, 104], [70, 174, 104], [71, 175, 104], [71, 176, 103], [72, 178, 102], [73, 179, 102], [75, 180, 102], [76, 181, 101], [78, 182, 100], [79, 182, 100], [81, 184, 99], [82, 186, 98], [83, 187, 98], [85, 189, 97], [85, 191, 97], [86, 194, 96], [86, 196, 96], [86, 198, 96], [88, 199, 95], [89, 200, 95], [90, 202, 94], [92, 203, 94], [98, 201, 92], [105, 200, 90], [111, 198, 88], [117, 196, 86], [131, 193, 81], [146, 189, 76], [159, 186, 72], [174, 182, 67], [179, 180, 65], [186, 178, 63], [191, 176, 61], [197, 174, 60], [200, 172, 59], [202, 171, 58], [205, 170, 58], [207, 168, 58], [210, 166, 58], [212, 165, 57], [214, 163, 57], [216, 162, 57], [217, 160, 56], [218, 159, 55], [219, 158, 54], [221, 156, 53], [221, 156, 51], [222, 154, 49], [223, 154, 46], [224, 153, 44], [224, 152, 42], [224, 152, 39], [225, 152, 36], [225, 151, 34], [226, 150, 32], [226, 149, 30], [227, 148, 28], [228, 148, 26], [229, 147, 26], [229, 146, 25], [230, 146, 24]]
PAL2 = [[235, 145, 24], [235, 142, 25], [234, 140, 25], [234, 138, 26], [233, 135, 26], [233, 133, 26], [232, 130, 27], [232, 128, 30], [231, 126, 33], [230, 123, 35], [230, 121, 38], [229, 119, 40], [229, 117, 42], [228, 115, 44], [227, 113, 46], [227, 111, 47], [226, 109, 49], [225, 107, 50], [224, 105, 51], [224, 103, 52], [223, 101, 53], [222, 98, 53], [220, 96, 53], [219, 94, 53], [218, 91, 53], [217, 89, 54], [215, 86, 54], [213, 84, 54], [211, 81, 54], [210, 79, 55], [208, 77, 56], [206, 74, 56], [204, 72, 57], [202, 70, 58], [201, 68, 58], [199, 65, 59], [197, 63, 60], [195, 60, 60], [193, 58, 61], [191, 55, 61], [189, 53, 62], [187, 51, 62], [186, 48, 64], [184, 47, 64], [184, 46, 66], [186, 46, 69], [187, 46, 72], [189, 47, 75], [190, 47, 77], [192, 48, 80], [194, 48, 83], [195, 49, 86], [197, 50, 88], [198, 50, 90], [200, 50, 93], [201, 50, 95], [202, 50, 98], [203, 50, 100], [204, 50, 102], [205, 50, 104], [206, 50, 106], [207, 50, 108], [208, 51, 110], [209, 51, 112], [210, 51, 114], [212, 52, 116], [213, 52, 118], [214, 53, 120], [215, 53, 122], [216, 53, 124], [216, 52, 126], [216, 52, 128], [216, 52, 130], [216, 50, 132], [216, 50, 134], [216, 48, 136], [216, 47, 138], [216, 46, 140], [215, 44, 142], [215, 42, 145], [214, 40, 147], [214, 38, 150], [213, 36, 152], [213, 34, 155], [212, 32, 158], [211, 30, 160], [209, 31, 162], [205, 33, 164], [202, 35, 165], [198, 36, 167], [194, 38, 169], [190, 39, 171], [186, 40, 172], [181, 42, 174], [177, 43, 176], [172, 44, 178], [168, 46, 180], [164, 48, 182], [161, 50, 184], [157, 52, 185], [154, 54, 187], [152, 57, 187], [151, 60, 188], [150, 64, 188], [149, 66, 189], [149, 70, 189], [148, 73, 189], [148, 76, 189], [147, 78, 190], [145, 80, 190], [143, 82, 192], [141, 84, 192], [139, 86, 194], [135, 88, 195], [132, 90, 196], [129, 92, 198], [126, 93, 199], [123, 95, 200], [120, 97, 202], [117, 98, 203], [114, 100, 204], [112, 102, 206], [109, 104, 206], [107, 106, 208], [104, 107, 209], [102, 109, 210], [99, 111, 211], [96, 112, 212], [94, 114, 214], [94, 116, 214], [94, 118, 214], [94, 120, 214], [93, 122, 214], [94, 124, 214], [94, 126, 214], [94, 128, 214], [94, 130, 214], [94, 132, 213], [94, 135, 213], [95, 137, 213], [95, 139, 213], [96, 141, 212], [97, 144, 212], [98, 146, 212], [98, 148, 212], [99, 151, 211], [100, 153, 211], [100, 156, 210], [101, 158, 210], [101, 160, 210], [101, 163, 210], [101, 166, 210], [101, 169, 210], [100, 172, 210], [100, 174, 210], [100, 178, 211], [99, 180, 211], [100, 182, 208], [100, 184, 206], [101, 185, 204], [101, 186, 202], [102, 188, 200], [103, 190, 199], [103, 191, 198], [104, 193, 196], [104, 194, 194], [104, 194, 192], [104, 195, 190], [103, 196, 188], [103, 196, 186], [102, 196, 184], [101, 196, 182], [99, 196, 178], [98, 195, 176], [96, 194, 174], [95, 194, 172], [93, 194, 169], [93, 194, 168], [93, 194, 166], [92, 195, 164], [92, 195, 162], [92, 196, 161], [92, 197, 159], [92, 198, 158], [92, 199, 156], [92, 200, 154], [92, 201, 152], [93, 202, 151], [93, 203, 149], [93, 204, 147], [93, 204, 146], [92, 205, 144], [92, 206, 142], [92, 206, 140], [92, 207, 138], [92, 208, 136], [91, 208, 134], [91, 210, 132], [91, 210, 130], [91, 211, 128], [91, 212, 126], [92, 214, 124], [92, 215, 122], [92, 216, 119], [92, 218, 117], [93, 219, 114], [93, 220, 112], [93, 222, 110], [93, 224, 107], [93, 224, 105], [93, 225, 102], [93, 226, 100], [93, 227, 98], [93, 229, 95], [94, 227, 93], [97, 224, 92], [100, 221, 91], [105, 221, 88], [110, 220, 86], [114, 220, 84], [119, 219, 82], [128, 217, 80], [136, 212, 80], [145, 207, 80], [153, 203, 80], [158, 200, 80], [162, 197, 79], [167, 195, 78], [172, 192, 77], [175, 190, 76], [178, 188, 74], [181, 187, 73], [185, 185, 72], [188, 183, 70], [191, 182, 69], [194, 180, 67], [197, 178, 66], [200, 176, 64], [202, 175, 63], [206, 173, 61], [208, 172, 60], [211, 170, 58], [214, 168, 56], [216, 167, 54], [217, 166, 51], [219, 164, 48], [220, 163, 46], [222, 162, 43], [223, 160, 40], [224, 159, 36], [226, 158, 33], [227, 156, 30], [229, 154, 29], [231, 151, 28], [232, 149, 27], [234, 147, 26]]
BLK = [16, 128, 128]
YEL = [231, 144, 22]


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


def kpi_groups():
    """(warm, band) per photo-palette group of 4 (palette index bits 7..2), see KPI above."""
    ys = [sum(PAL[4 * g + k][0] for k in range(4)) / 4.0 for g in range(64)]
    us = [sum(PAL[4 * g + k][1] for k in range(4)) / 4.0 for g in range(64)]
    d = ys.index(min(ys))                                  # the photo's darkest group (44)
    out = []
    for g in range(64):
        if g <= d:
            band = int(round(KPAL_TOP * (d - g) / float(d)))
        else:
            band = int(round(KPAL_TOP * (g - d) / float(64 - d)))
        out.append((1 if 4 * us[g] + 2 >= 512 else 0, band))
    # the key fill (YEL) reads group 0: it must be the yellow's own place (warm, top)
    assert out[0] == (1 if 4 * YEL[1] + 2 >= 512 else 0, KPAL_TOP)
    return out


def kpi_words():
    """512 words: slot (step mod 8) & group -> the shared word (slot & warm & band) of kpal_words(post13 = True)."""
    w = kpal_words(True)
    q = kpi_groups()
    return [w[(s << 6) | (q[g][0] << 5) | q[g][1]] for s in range(8) for g in range(64)]


def bits(v, w):
    return '"' + format(v & ((1 << w) - 1), "0" + str(w) + "b") + '"'


def arr(name, typ, vals, w):
    rows = []
    for i in range(0, len(vals), 16):
        rows.append("        " + ", ".join(bits(v, w) for v in vals[i:i + 16]))
    return "    constant " + name + " : " + typ + " := (\n" + ",\n".join(rows) + "\n    );"


def emit():
    code = [int(c, 16) for c in SCENE]           # row-major, 128 x 96
    busy = [int(c) for c in BUSY]                # row-major, 32 x 48
    cs = []
    for rp in (0, 1):
        for cp in (0, 1):
            for blk in range(3):
                vals = []
                for cb4 in range(16):
                    for rb in range(64):
                        cb = blk * 16 + cb4
                        vals.append(code[(2 * rb + rp) * 96 + 2 * cb + cp])
                cs.append(arr("C_SC%d%d%d" % (rp, cp, blk), "t_sc", vals, 4))
    bz = [0] * 2048
    for r in range(32):
        for c in range(48):
            bz[r * 48 + c] = busy[r * 48 + c]
    cs.append(arr("C_BUSY", "t_busy", bz, 2))
    cs.append(arr("C_PYU", "t_pyu", [(p[0] << 8) | p[1] for p in PAL + PAL2], 16))
    cs.append(arr("C_PV", "t_pv", [p[2] for p in PAL + PAL2], 8))
    cs.append(arr("C_LEV", "t_lev", LEV + [0], 8))
    cs.append(arr("C_KPI", "t_kpal", kpi_words(), 16))   # v0.7.0 K5 Palette steps 2..9 (post13)
    txt = ("-- idol_pkg.vhd -- GENERATED by idol.py; edit the generator, not this file.\n\n"
           "library ieee;\nuse ieee.std_logic_1164.all;\n\npackage idol_pkg is\n"
           "    type t_sc is array(0 to 1023) of std_logic_vector(3 downto 0);\n"
           "    type t_busy is array(0 to 2047) of std_logic_vector(1 downto 0);\n"
           "    type t_pyu is array(0 to 511) of std_logic_vector(15 downto 0);\n"
           "    type t_pv is array(0 to 511) of std_logic_vector(7 downto 0);\n"
           "    type t_lev is array(0 to 15) of std_logic_vector(7 downto 0);\n"
           "    type t_kpal is array(0 to 511) of std_logic_vector(15 downto 0);\n"
           "    constant C_YEL_Y : integer := %d;\n    constant C_YEL_U : integer := %d;\n"
           "    constant C_YEL_V : integer := %d;\n" % tuple(YEL) +
           "    constant C_BLK_Y : integer := %d;\n    constant C_BLK_U : integer := %d;\n"
           "    constant C_BLK_V : integer := %d;\n" % tuple(BLK) +
           "\n".join(cs) + "\nend package idol_pkg;\n")
    with open(os.path.join(HERE, "idol_pkg.vhd"), "w") as fh:
        fh.write(txt)


if __name__ == "__main__":
    emit()

 .text
 .global start
start:
 MOVW DP,#0x3e2
 MOV AL,@0x03
 SUB AL,@0x04
 CMPB AL,#50
 BF finish,LO
 MOVL ACC,@0x14
 SUBL ACC,@0x18
 CMPL ACC,@0x10
 BF finish,GEQ
 OR @0x3c,#0x0002
 AND @0x3c,#0xfffe
 MOVB @0x03,#3,UNC
 INC @0x05
 MOV AL,@0x05
 ADDB AL,#-1
 SBF finish,EQ
 MOVB ACC,#7
finish:
 LRETR

from pathlib import Path
import os,subprocess,shutil,tempfile,xml.etree.ElementTree as ET,sys
root=Path(__file__).resolve().parent
tools=Path(os.environ.get('ARM_BIN',r'D:\keil-wer5\ARM\ARMCLANG\bin'))
assert (root/'Flight/HardWare/Protocol.h').read_bytes()==(root/'Remote/HardWare/Protocol.h').read_bytes()
def run(name,*args):
    subprocess.run([tools/(name+'.exe'),*args],check=True)
for name in sys.argv[1:] or ['Flight','Remote']:
    assert name in ['Flight','Remote']
    src=root/name
    with tempfile.TemporaryDirectory() as tmp:
        os.chdir(tmp)
        try:
            for folder in ['User','Start','Library','System','HardWare']:
                shutil.copytree(src/folder,folder)
            files=[p.text for p in ET.parse(src/'Project.uvprojx').iter('FilePath') if p.text.endswith('.c') and 'core_cm3.c' not in p.text]
            files=[f for f in files if 'Library' not in f or Path(f).stem.split('_')[-1] in ('misc','adc','dma','gpio','iwdg','rcc','tim','flash','exti','pwr','bkp')]
            run('armclang','--target=arm-arm-none-eabi','-mcpu=cortex-m3','-mthumb','-std=c99','-O1','-ffunction-sections','-fdata-sections','-fno-fast-math','-DUSE_STDPERIPH_DRIVER','-DSTM32F10X_MD','-IStart','-IUser','-ILibrary','-ISystem','-IHardWare','-IHardWare/Mpu6050','-Wno-invalid-source-encoding','-Wno-nonportable-include-path','-c',*files)
            run('armasm','--cpu','Cortex-M3','-o','boot.o','Start/startup_stm32f10x_md.s')
            run('armlink','--cpu=Cortex-M3','--ro-base=0x08000000','--rw-base=0x20000000','--first=boot.o(RESET)','--entry=Reset_Handler','--map','--info=sizes','--list='+name+'.map','-o',name+'.axf',*Path('.').glob('*.o'))
            run('fromelf','--i32combined','--output='+name+'.hex',name+'.axf')
            run('fromelf','--bin','--output='+name+'.bin',name+'.axf')
            import struct
            data=Path(name+'.bin').read_bytes()
            sp,reset=struct.unpack_from('<II',data)
            assert len(data)<=65536 and 0x20000000<sp<=0x20005000 and reset&1 and 0x08000000<=reset<0x08000000+len(data)
            import re
            listing=Path(name+'.map').read_text(errors='replace')
            for vector,handler in [(3,'HardFault_Handler'),(41,'TIM1_UP_IRQHandler')]:
                addr=struct.unpack_from('<I',data,4*vector)[0]
                assert addr&1 and re.search(r'0x%08x\s+.*\.text\.%s\s'%(addr-1,handler),listing)
            raw=bytearray()
            for line in Path(name+'.hex').read_text().splitlines():
                rec=bytes.fromhex(line[1:])
                assert line.startswith(':') and len(rec)==rec[0]+5 and sum(rec)%256==0
                if rec[3]==4: base=int.from_bytes(rec[4:-1],'big')<<16
                if rec[3]==0:
                    assert base+int.from_bytes(rec[1:3],'big')==0x08000000+len(raw)
                    raw.extend(rec[4:-1])
            assert raw==data and rec[3]==1
            for s in ['.hex','.axf','.map','.bin']:
                shutil.copy2(name+s,src/'Objects')
            print(name,len(data),hex(sp),hex(reset),flush=True)
        finally:
            os.chdir(root)

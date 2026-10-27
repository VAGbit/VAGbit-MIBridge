"""VAGbit PQ Windows serial recorder. pip install pyserial; python windows_serial_logger.py --port COM18"""
import argparse, datetime, os, pathlib, queue, sys, threading, time
import serial

COMMANDS = {'1':'ON','2':'VOLUP','3':'VOLDOWN','4':'NEXT','5':'PREV','6':'VOICE','7':'OFF'}

def main():
    p=argparse.ArgumentParser(description='VAGbit PQ serial recorder, no terminal rendering of CAN frames')
    p.add_argument('--port',required=True,help='e.g. COM18')
    p.add_argument('--baud',type=int,default=921600)
    p.add_argument('--out',default='logs')
    args=p.parse_args()
    folder=pathlib.Path(args.out);folder.mkdir(parents=True,exist_ok=True)
    dest=folder/('VAGbit_PQ_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'.log')
    q=queue.Queue()
    stop=threading.Event()
    def read_keyboard():
        print('Commands: 1=ON 2=VOLUP 3=VOLDOWN 4=NEXT 5=PREV 6=VOICE 7=OFF')
        print('Or type ANY TEXT, including comments. /quit ends recording.')
        while not stop.is_set():
            try: s=input('> ')
            except EOFError: break
            if s.strip().lower()=='/quit':q.put(None);break
            q.put(s)
    try:
        with serial.Serial(args.port,args.baud,timeout=0.05,write_timeout=0.25) as ser, open(dest,'wb',buffering=1024*1024) as file:
            print('Recording to:',dest.resolve())
            time.sleep(0.25)
            threading.Thread(target=read_keyboard,daemon=True).start()
            total=0;last=time.monotonic();partial=bytearray()
            while True:
                try: cmd=q.get_nowait()
                except queue.Empty:cmd='__NO_COMMAND__'
                if cmd is None:break
                if cmd!='__NO_COMMAND__':
                    send=COMMANDS.get(cmd.strip(),cmd)
                    # Immediately write a HOST INPUT to the log before serial transmission.
                    # ISO clock and exact original typed text preserved (escaped newlines).
                    stamp=datetime.datetime.now(datetime.timezone.utc).isoformat()
                    hostline=f'# HOST_INPUT,{stamp},{cmd.encode("unicode_escape").decode("ascii")},sent={send.encode("unicode_escape").decode("ascii")}\n'.encode('utf-8')
                    file.write(hostline)
                    try:ser.write(send.encode('utf-8',errors='replace')+b'\n')
                    except serial.SerialTimeoutException:print('WARNING: TX busy; host input preserved')
                block=ser.read(ser.in_waiting or 1)
                if block:
                    file.write(block);total+=len(block)
                if time.monotonic()-last>=5:
                    file.flush();os.fsync(file.fileno());last=time.monotonic()
                    print(f'\n{total:,} bytes received, saved to {dest.name}')
            # Flush buffered bytes on a clean stop.
            deadline=time.monotonic()+0.4
            while time.monotonic()<deadline:
                block=ser.read(ser.in_waiting or 1)
                if block:file.write(block)
            file.flush();os.fsync(file.fileno())
    except serial.SerialException as e:
        print('Serial error:',e,'\nPartial log (if any):',dest)
        sys.exit(1)
    finally:stop.set()
    print('Saved:',dest.resolve())
if __name__=='__main__':main()

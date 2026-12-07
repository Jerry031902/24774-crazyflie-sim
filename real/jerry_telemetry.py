"""Host-only late-callback guard for the pinned Jerry logger; no flight changes."""
import csv
import threading
import time


def guarded_telemetry(parent,blocks,log_config):
    class GuardedTelemetry(parent):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            self.lock=threading.RLock();self.accepting=True;self.closed=False;self.callbacks=[]

        def start(self):
            for name,(period,variables) in blocks.items():
                config=log_config(name=name,period_in_ms=period)
                for variable in variables:config.add_variable(variable)
                self.cf.log.add_config(config)
                file=(self.directory/f'{name}.csv').open('w',newline='')
                writer=csv.writer(file);writer.writerow(['timestamp_ms','host_s']+variables)
                self.files.append(file);self.configs.append(config);self.counts[name]=0
                def data(timestamp,values,_,name=name,variables=variables,writer=writer):
                    with self.lock:
                        if not self.accepting:return
                        try:
                            writer.writerow([timestamp,round(time.monotonic()-self.origin,4)]+[values[v] for v in variables])
                            self.latest.update(values);self.counts[name]+=1
                            if name == "wb_state":
                                self.last_state_s = time.monotonic()
                        except Exception as error:self.errors.append(f'{name}: {error}')
                def error(_,message,name=name):
                    with self.lock:
                        if self.accepting:self.errors.append(f'{name}: {message}')
                for caller,callback in ((config.data_received_cb,data),(config.error_cb,error)):
                    caller.add_callback(callback);self.callbacks.append((caller,callback))
            for config in self.configs:config.start()
            self.cf.console.receivedChar.add_callback(self.on_console)

        def on_console(self,text):
            with self.lock:
                if self.accepting:super().on_console(text)

        def close(self):
            with self.lock:
                if self.closed:return
                self.accepting=False;self.closed=True
            for caller,callback in self.callbacks:
                try:caller.remove_callback(callback)
                except Exception:pass
            super().close()
    return GuardedTelemetry

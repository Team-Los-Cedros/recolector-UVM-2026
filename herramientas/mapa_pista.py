"""Mapa local de entrenamiento UVM. El control físico pasa por la consola PISTA."""
import ast
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

HERE = Path(__file__).resolve().parent
COLORS = {"Amarillo": "#f2cc45", "Verde": "#45a87a", "Rojo": "#df645d", "Azul": "#568cd4"}
SIZE = 490


def advance(pose, left, right, scale, turn):
    x, y, heading = pose
    angle = math.radians((right - left) * 90 / turn)
    distance = (left + right) / (2 * scale)
    if abs(angle) > 1e-8:
        distance *= math.sin(angle / 2) / (angle / 2)
    mid = math.radians(heading) + angle / 2
    return [x + distance * math.sin(mid), y - distance * math.cos(mid),
            (heading + math.degrees(angle)) % 360]


class Map:
    def __init__(self, root):
        self.root = root
        root.title("UVM · Mapa de entrenamiento")
        self.width = self.height = 300.
        self.scale, self.turn = 18.5, 634.
        self.entries, self.corners, self.events = {}, {}, []
        self.pose = self.origin = self.last = None
        self.mode = "pose"
        self.proc = None
        self.ready = self.marked = self.closing = False
        self.queue = queue.Queue()
        self.color = tk.StringVar(value="Azul")
        self.status = tk.StringVar(value="Simulación local")
        self.note = tk.StringVar(value="Pulsa donde está el centro del eje. Después pulsa hacia donde mira.")
        self.guide = tk.StringVar()
        box = ttk.Frame(root, padding=14)
        box.pack()
        ttk.Label(box, text="Mapa de entrenamiento", font=("Segoe UI", 18, "bold")).grid(row=0,column=0,sticky="w")
        self.canvas = tk.Canvas(box, width=SIZE+24, height=SIZE+24, background="#edf1ef", highlightthickness=0)
        self.canvas.grid(row=1,column=0)
        self.canvas.bind("<Button-1>", self.click)
        panel = ttk.Frame(box, padding=(16,0,0,0))
        panel.grid(row=1,column=1,sticky="n")
        def button(title, action):
            ttk.Button(panel,text=title,command=action).pack(fill="x",pady=2)
        button("Dimensiones y calibración", self.settings)
        button("Situar robot y rumbo", lambda:self.select("pose"))
        combo = ttk.Combobox(panel,textvariable=self.color,values=list(COLORS),state="readonly")
        combo.pack(fill="x",pady=(10,2))
        combo.bind("<<ComboboxSelected>>", lambda e:self.draw())
        button("Asignar esquina al color",lambda:self.select("corner"))
        button("Marcar entrada del color",lambda:self.select("entry"))
        button("Conectar al robot",self.connect)
        button("Introducir margen medido",self.margin)
        self.ms = tk.StringVar(value="150")
        ttk.Label(panel,text="Duración del pulso (ms)").pack()
        ttk.Spinbox(panel,from_=20,to=750,increment=10,textvariable=self.ms).pack(fill="x")
        pad=ttk.Frame(panel)
        pad.pack()
        for key,icon,r,c in [("w","↑",0,1),("s","↓",1,1),("a","↶",1,0),("d","↷",1,2)]:
            ttk.Button(pad,text=icon,width=5,command=lambda k=key:self.move(k)).grid(row=r,column=c)
        button("Guardar mapa y recorrido",self.save)
        button("Abrir mapa",self.load)
        button("Cómo usar el mapa",self.help)
        ttk.Label(panel,textvariable=self.status,wraplength=235).pack(pady=5)
        ttk.Label(box,textvariable=self.note,wraplength=740).grid(row=2,columnspan=2,sticky="w")
        ttk.Label(box,textvariable=self.guide,wraplength=740).grid(row=3,columnspan=2,sticky="w")
        root.protocol("WM_DELETE_WINDOW",self.close)
        self.draw()
        root.after(80,self.poll)

    def help(self):
        messagebox.showinfo("Práctica de localización",
            "1. Mide el interior del marco y configura sus dimensiones. Mantén siempre el mismo lado de la pista arriba.\n\n"
            "2. Selecciona cada color y asigna su esquina. Marca la entrada en el punto medido de la unión blanco/color por donde quieras entrar.\n\n"
            "3. Ensaya con las flechas en simulación. Para medir, conecta al robot cuando termine cualquier otra ronda. Sitúa el centro del eje y su rumbo con dos clics.\n\n"
            "4. Introduce el margen medido y mueve por pulsos. La flecha muestra la orientación estimada. La línea punteada apunta a la entrada seleccionada.\n\n"
            "5. Al llegar a una referencia física, vuelve a situar el eje y el rumbo. El archivo JSON conserva la estimación anterior y esa corrección manual. Guarda antes de salir.")

    def select(self, mode):
        if self.proc and not self.ready: return
        self.mode=mode
        self.note.set({"pose":"Pulsa el centro del eje del robot y después un punto hacia donde mira.",
                       "corner":"Pulsa dentro de la esquina que ocupa ese color en tu pista.",
                       "entry":"Pulsa un punto de entrada observado en la unión blanco/color."}[mode])

    def factor(self):
        return SIZE/max(self.width,self.height)

    def click(self,e):
        if self.proc and not self.ready: return
        x,y=(e.x-12)/self.factor(),(e.y-12)/self.factor()
        if not (0<=x<=self.width and 0<=y<=self.height): return
        color=self.color.get()
        if self.mode=="pose":
            self.origin=[x,y]
            self.mode="heading"
            self.note.set("Ahora pulsa hacia donde mira la garra.")
        elif self.mode=="heading":
            dx,dy=x-self.origin[0],y-self.origin[1]
            if math.hypot(dx,dy)<1: return
            self.pose=[*self.origin,math.degrees(math.atan2(dx,-dy))%360]
            self.events.append({"tipo":"referencia manual","pose":self.pose[:]})
            self.mode=""
            self.note.set("Posición confirmada. Usa las flechas para trazar el recorrido.")
        elif self.mode=="corner":
            idx=int(x>self.width/2)+2*int(y>self.height/2)
            self.corners={k:v for k,v in self.corners.items() if v!=idx}
            self.corners[color]=idx
            self.mode=""
            self.note.set("Esquina asignada. Marca la entrada observada de ese color.")
        elif self.mode=="entry":
            self.entries[color]=[x,y]
            self.mode=""
            self.note.set("Entrada guardada. Selecciona su color para consultar distancia y giro.")
        self.draw()

    def draw(self):
        c=self.canvas
        c.delete("all")
        f=self.factor()
        def xy(x,y): return (12+x*f,12+y*f)
        w,h=self.width,self.height
        c.create_rectangle(*xy(0,0),*xy(w,h),fill="white",outline="#26332e",width=3)
        for name,i in self.corners.items():
            x,y=w*(i%2),h*(i//2)
            c.create_polygon(*xy(x,y),*xy(w/2,y),*xy(x,h/2),fill=COLORS[name])
        prev=None
        for event in self.events:
            pos=xy(*event["pose"][:2])
            if prev and event["tipo"]=="pulso": c.create_line(*prev,*pos,fill="#3c5366",width=2)
            prev=pos
        for name,(x,y) in self.entries.items():
            a,b=xy(x,y)
            c.create_oval(a-6,b-6,a+6,b+6,fill=COLORS[name],outline="#172d36",width=2)
            c.create_text(a,b+12,text=name)
        self.guide.set(f"Pista {w:g} × {h:g} cm · Las esquinas dibujadas son esquemáticas.")
        if self.pose:
            x,y,heading=self.pose
            a,b=xy(x,y)
            color=self.color.get()
            if color in self.entries:
                tx,ty=self.entries[color]
                delta=(math.degrees(math.atan2(tx-x,y-ty))-heading+180)%360-180
                c.create_line(a,b,*xy(tx,ty),dash=(5,4),fill="#344452")
                self.guide.set(f"{color} · Distancia directa {math.hypot(tx-x,ty-y):.1f} cm · Giro {abs(delta):.0f}° {'derecha' if delta>=0 else 'izquierda'} · Comprueba obstáculos.")
            c.create_oval(a-8,b-8,a+8,b+8,fill="#182d38")
            rad=math.radians(heading)
            c.create_line(a,b,a+22*math.sin(rad),b-22*math.cos(rad),arrow=tk.LAST,width=3)

    def settings(self):
        if self.events or self.entries or self.corners:
            return messagebox.showinfo("Escala","Define la escala al iniciar un mapa vacío.")
        vals=self.numbers("Ancho y fondo (cm), grados de rueda/cm, diferencia de grados por giro de 90°", [self.width,self.height,self.scale,self.turn])
        if vals:
            self.width,self.height,self.scale,self.turn=vals
            self.draw()

    def numbers(self,label,defaults):
        s=simpledialog.askstring("Medidas",label+"\nSepara los valores con espacios.",initialvalue=" ".join(map(str,defaults)))
        if s is None: return
        try:
            vals=list(map(float,s.split()))
            if len(vals)!=4 or not all(math.isfinite(x) and x>0 for x in vals): raise ValueError
            return vals
        except ValueError: messagebox.showerror("Medidas","Introduce cuatro números positivos con punto decimal.")

    def connect(self):
        if self.proc: return
        if self.pose or self.events:
            if not messagebox.askyesno("Conectar","¿Iniciar un recorrido físico nuevo? Se conservan las entradas y esquinas. Guarda antes el recorrido si lo necesitas."): return
        self.proc=subprocess.Popen([sys.executable,"-u",str(HERE/"pista.py"),"robot"],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding="utf-8",errors="replace",
            env=dict(os.environ,PYTHONIOENCODING="utf-8"))
        self.pose=self.last=None
        self.events=[]
        self.mode="pose"
        self.marked=self.ready=False
        self.draw()
        self.status.set("Conectando por SSH…")
        proc=self.proc
        def read():
            for line in proc.stdout: self.queue.put(line.strip())
            self.queue.put(None)
        threading.Thread(target=read,daemon=True).start()

    def send(self,cmd):
        if not self.ready: return
        self.ready=False
        try:
            self.proc.stdin.write(cmd+"\n")
            self.proc.stdin.flush()
        except (OSError,ValueError): self.status.set("Enlace interrumpido.")

    def poll(self):
        while not self.queue.empty():
            line=self.queue.get()
            if line is None:
                self.proc=None
                self.ready=self.marked=False
                self.pose=None
                self.status.set("Sesión cerrada · Modo simulación")
                self.mode="pose"
                self.draw()
                if self.closing: return self.root.destroy()
            elif line=="pista >":
                self.ready=True
                if self.closing: self.send("fin")
                elif not self.marked:
                    self.marked=True
                    self.send("marca")
                    self.status.set("Robot conectado")
                    self.note.set("Sitúa el robot y su rumbo. Introduce el margen antes de mover.")
            elif "tramo encoder > " in line:
                row=ast.literal_eval(line.split("tramo encoder > ",1)[1])
                now=(row["izq_grados"],row["der_grados"])
                if self.last is not None and self.pose:
                    self.record(now[0]-self.last[0],now[1]-self.last[1],"robot")
                self.last=now
            elif any(word in line for word in ("aviso >", "freno >", "interrumpida", "margen restante cm")):
                self.note.set(line)
        self.root.after(80,self.poll)

    def margin(self):
        if not self.proc or not self.ready: return self.note.set("Conecta el robot y espera a que esté listo.")
        vals=self.numbers("Distancia libre (cm), velocidad máxima (cm/s), reserva e inercia (cm)",[])
        if vals: self.send("margen "+" ".join(map(str,vals)))

    def record(self,left,right,source):
        self.pose=advance(self.pose,left,right,self.scale,self.turn)
        self.events.append(dict(tipo="pulso",origen=source,izq_deg=left,der_deg=right,pose=self.pose[:]))
        self.note.set(f"{source} · Izquierda {left:+.1f}° · Derecha {right:+.1f}° · Posición estimada ({self.pose[0]:.1f}, {self.pose[1]:.1f}) cm")
        self.draw()

    def move(self,key):
        if self.pose is None or self.mode=="heading": return self.note.set("Sitúa el robot y confirma su rumbo primero.")
        try:
            ms=int(self.ms.get())
            if not 20<=ms<=750: raise ValueError
        except ValueError: return self.note.set("Usa un pulso entre 20 y 750 ms.")
        if self.proc:
            if self.last is None: return self.note.set("Esperando la referencia de encoders.")
            self.send(f"{key} {ms}")
        else:
            signs={"w":(1,1),"s":(-1,-1),"a":(1,-1),"d":(-1,1)}[key]
            self.record(signs[0]*ms*.25,signs[1]*ms*.25,"simulado")

    def save(self):
        path=filedialog.asksaveasfilename(defaultextension=".json",filetypes=[("Mapa UVM","*.json")])
        if path:
            data=dict(version=1,escala=[self.width,self.height,self.scale,self.turn],esquinas=self.corners,
                      entradas_cm=self.entries,recorrido=self.events)
            Path(path).write_text(json.dumps(data,indent=2,ensure_ascii=False),encoding="utf-8")

    def load(self):
        if self.proc: return self.note.set("Abre mapas antes de conectar el robot.")
        path=filedialog.askopenfilename(filetypes=[("Mapa UVM","*.json")])
        if not path: return
        try:
            data=json.loads(Path(path).read_text(encoding="utf-8"))
            if data["version"]!=1: raise ValueError("Versión desconocida")
            self.width,self.height,self.scale,self.turn=data["escala"]
            self.entries,self.corners,self.events=data["entradas_cm"],data["esquinas"],data["recorrido"]
            self.pose=self.events[-1]["pose"] if self.events else None
            self.mode="" if self.pose else "pose"
            self.draw()
        except (KeyError,ValueError,TypeError,OSError,IndexError) as exc: messagebox.showerror("Mapa",str(exc))

    def close(self):
        if self.proc:
            self.closing=True
            self.status.set("Cerrando sesión y recuperando bitácora…")
            if self.ready: self.send("fin")
        else: self.root.destroy()


if __name__=="__main__":
    root=tk.Tk()
    Map(root)
    root.mainloop()

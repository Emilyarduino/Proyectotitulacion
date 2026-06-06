from pyRobotics import *
import matplotlib.pyplot as plt
import time
from pyArduino import *
from scipy.ndimage import gaussian_filter1d

#################### TIEMPO ###################

tf = 140 # tiempo de simulacion
ts = 0.1 #  tiempo de muestreo
t = np.arange(0,tf+ts,ts) # vector tiempo

N = len(t) # cantidad de muestras

################### PARAMETROS ROBOT ###################
a = 0.30 # Distancia desde el centro del eje de las ruedas al punto de control

################### CONDICIONES INICIALES ###################

# Asignar memoria 
x1 = np.zeros(N+1) 
y1 = np.zeros(N+1)
phi = np.zeros(N+1)

hx = np.zeros(N+1) 
hy = np.zeros(N+1)

x1[0] = 0
y1[0] = 0
phi[0] = np.pi/2 # Orientacion inicial en radianes [rad]

# Cinematica directa

hx[0] = x1[0]+a*np.cos(phi[0]);  # Posicion inicial en el eje x en metros [m]
hy[0] = y1[0]+a*np.sin(phi[0]);  # Posicion inicial en el eje y en metros [m]

################### CAMINO DESEADO ####################
vMax = 0.3
div = 700
px = []
py = []
# Camino de n lineas
pointX = [0,0,4.5,4.5,4.5,4.5,4.0,3.5,3.5,0,0]
pointY = [0,2,2,5.33,7.13,9.50,9.50,9.50,2,2,0]

for p in range(len(pointX)-1):
     px.append(np.linspace(pointX[p],pointX[p+1],div))
     py.append(np.linspace(pointY[p],pointY[p+1],div))

pxd = np.hstack(px)
pyd = np.hstack(py)

# ==========================================
# SUAVIZADO ESPACIAL DE LA TRAYECTORIA
# ==========================================

pxd = gaussian_filter1d(pxd, sigma=30)
pyd = gaussian_filter1d(pyd, sigma=30)

sizePoints = len(pxd) # cantidad de puntos

beta = np.zeros(sizePoints)

# Calculo del angulo beta
for p in range(sizePoints):

    if p == 0:
        beta[p] = np.arctan2(
            pyd[p+1]-pyd[p],
            pxd[p+1]-pxd[p]
        )

    else:
        beta[p] = np.arctan2(
            pyd[p]-pyd[p-1],
            pxd[p]-pxd[p-1]
        )

print("beta[0] =", beta[0])
print("beta[1] =", beta[1])
print("beta[2] =", beta[2])
print("beta[3] =", beta[3])
################### VELOCIDADES DE REFERENCIA #################### 

uRef = np.zeros(N)  # Velocidad lineal en metros/segundos [m/s]
wRef = np.zeros(N) # Velocidad angular en radianes/segundos [rad/s]

################### VELOCIDADES MEDIDAS #################### 

uMeas = np.zeros(N)  # Velocidad lineal en metros/segundos [m/s]
wMeas = np.zeros(N)  # Velocidad angular en radianes/segundos [rad/s]

################## COMUNICACION SERIAL #########################
port = 'COM5'
baudRate = 9600 # Baudios
arduino = serialArduino(port,baudRate,2)

arduino.readSerialStart()
################### ERRORES ####################
hxe = np.zeros(N) 
hye = np.zeros(N)

# Puntos de parada
stops = [
    [4.5,5.33],
    [4.5,7.13],
    [4.5,8.93]
]

currentStop = 0
stopTime = 5  # segundos
pauseCounter = 0
################### BUCLE ####################

pos = 0
control_active = True
for k in range(N):
     start_time = time.time() # Tiempo actual
     #################### CONTROL DE PAUSAS#####################
     if pauseCounter > 0:
         pauseCounter -= 1

         arduino.sendData([0,0])

         uRef[k] = 0
         wRef[k] = 0

         uMeas[k] = 0
         wMeas[k] = 0

    
         x1[k+1] = x1[k]
         y1[k+1] = y1[k]
         phi[k+1] = phi[k]

         hx[k+1] = hx[k]
         hy[k+1] = hy[k]

         time.sleep(ts)   
    
         continue
         

     #################### CONTROL #####################

     # Punto mas cercano
     searchEnd = min(pos + 200, sizePoints)

     minimo = 100
     newPos = pos

     for p in range(pos, searchEnd):

         aux = np.sqrt((pxd[p]-hx[k])**2 + (pyd[p]-hy[k])**2)

         if aux < minimo:
             minimo = aux
             newPos = p

     pos = newPos
     if minimo < 0.10:
         pos = min(pos + 1, sizePoints - 1)

     if 345 <= pos <= 355:
         print("***** CAMBIO DE SEGMENTO *****")
         print("pos =", pos)
         print("beta =", beta[pos])

     print("searchEnd =", searchEnd)
     print("sizePoints =", sizePoints)
     print("hx =", hx[k], "hy =", hy[k])
     print("pos =", pos)
     print("px =", pxd[pos], "py =", pyd[pos])

     print(
         f"pos={pos}, "
         f"px={pxd[pos]:.2f}, "
         f"py={pyd[pos]:.2f}"
     )
     print(
         f"pos={pos}, "
         f"beta={beta[pos]:.3f}"
     )
     print("Distancia minima =", minimo)
     print("Punto cercano =", pxd[pos], pyd[pos])
     ##for i in range(max(0,pos-3), min(sizePoints,pos+4)):
         ##d = np.sqrt((pxd[i]-hx[k])**2 + (pyd[i]-hy[k])**2)
         ##print(i, pxd[i], pyd[i], d)
     # Errores
     hxe[k] = pxd[pos] - hx[k]
     hye[k] = pyd[pos] - hy[k]

     he = np.array([[hxe[k]],[hye[k]]])

     print(
         f"pos={pos}, "
         f"hx={hx[k]:.2f}, "
         f"hy={hy[k]:.2f}, "
         f"hxe={hxe[k]:.2f}, "
         f"hye={hye[k]:.2f}"
     )
     print("POS ACTUAL =", pos)
     print("DIST =", minimo)
     print("ERROR =", np.linalg.norm(he))

     # Matriz Jacobiana
     print("phi=", phi[k])
     J = np.array([[ np.cos(phi[k]), - a*np.sin(phi[k])],
                   [ np.sin(phi[k]),  a*np.cos(phi[k])]])

     # Parametros de control
     K = np.array([[ 0.8, 0],
                   [ 0, 0.8]])

     # Velocidad deseada
     pxdp = vMax*np.cos(beta[pos]);
     pydp = vMax*np.sin(beta[pos]);
        
     pdp = np.array([[pxdp], [pydp]])
     
     # Ley de control
     print("he=",he.flatten())
     print("pdp=",pdp.flatten())
     qpRef = np.linalg.pinv(J)@(pdp+K@he)
     print("qpRef=",qpRef.flatten())
     #################### APLICAR ACCIONES DE CONTROL #####################

     uRef[k] = qpRef[0][0]
     wRef[k] = qpRef[1][0]

     uRef[k] = np.clip(uRef[k],-0.20,0.20)
     wRef[k] = np.clip(wRef[k],-1.5,1.5)

     arduino.sendData([uRef[k],wRef[k]])

     uMeas[k] = arduino.rawData[0]
     wMeas[k] = arduino.rawData[1]

     if abs(wRef[k]) < 0.1:
         print(
             f"RECTA -> wRef={wRef[k]:.3f}, "
             f"wMeas={wMeas[k]:.3f}"
         )

     if abs(uMeas[k]) < 0.03:
         uMeas[k] = 0

     if abs(wMeas[k]) < 0.10:
         wMeas[k] = 0

     print(
         f"uRef={uRef[k]:.3f}, "
         f"wRef={wRef[k]:.3f}, "
         f"uMeas={uMeas[k]:.3f}, "
         f"wMeas={wMeas[k]:.3f}"
     )
     # Verificar puntos de parada
     # Verificar puntos de parada
     if currentStop < len(stops):

         stopX = stops[currentStop][0]
         stopY = stops[currentStop][1]

         distStop = np.sqrt((hx[k]-stopX)**2 + (hy[k]-stopY)**2)

         if distStop < 0.15:

              print(f"Parada en ({stopX},{stopY})")

              pauseCounter = int(stopTime/ts)
              currentStop += 1

              pos = np.argmin((pxd - hx[k])**2 + (pyd - hy[k])**2)
               

     # Integral numerica
     phi[k+1] = phi[k]+ts*wMeas[k]

     # Modelo cinemático
     
     x1p = uMeas[k]*np.cos(phi[k+1])
     y1p = uMeas[k]*np.sin(phi[k+1])
     
     # Integral numerica
     x1[k+1] = x1[k] + ts*x1p
     y1[k+1] = y1[k] + ts*y1p
     
     # Cinematica directa   
     hx[k+1] = x1[k+1]+a*np.cos(phi[k+1]);  # Posicion inicial en el eje x en metros [m]
     hy[k+1] = y1[k+1]+a*np.sin(phi[k+1]);   # Posicion inicial en el eje y en metros [m]

     elapsed_time = time.time() - start_time # Tiempo transcurrido
     
     time.sleep(max(0, ts - elapsed_time))

################## COMUNICACION SERIAL #########################

arduino.sendData([0,0]) # Detener robot     
arduino.close() # Cerrar puerto serial 
     

################### SIMULACION VIRTUAL #################### 

# Cargar componentes del robot
pathStl = "stl"
color = ['yellow','black','gray','gray','white','blue']
uniciclo = robotics(pathStl,color) # Instanciar objeto robotics (carpeta que almacena los .stl, color de los componentes del robot)

# Configurar escena
xmin = -1
xmax = 6
ymin = -1
ymax = 10
zmin = 0
zmax = 2
bounds = [xmin, xmax, ymin, ymax, zmin, zmax]
uniciclo.configureScene(bounds) # Configrar escena (limites)

# Mostrar graficas 
uniciclo.plotDesiredTrajectory(pxd,pyd) # Graficar Trayectoria deseada
uniciclo.initTrajectory(hx,hy) # Graficar Trayectoria realizada por el robot

# Mostrar robots
escala = 5
uniciclo.initRobot(x1,y1,phi,escala) # Mostrar robot

 # Iniciar simulacion          
uniciclo.startSimulation(10,ts) # Iniciar simulacion en el entorno virtual

############################## Graficas ######################
# https://matplotlib.org/3.3.1/api/_as_gen/matplotlib.pyplot.plot.html

# Errores
fig = plt.figure()
plt.plot(t,hxe,'b',linewidth = 2, label='hxe')
plt.plot(t,hye,'r',linewidth = 2,  label='hye')
plt.legend(loc='upper right')
plt.xlabel('Tiempo [s]')
plt.ylabel('Error [m]')
plt.grid()

# Acciones de control
fig = plt.figure()
plt.subplot(211)
plt.plot(t,uMeas,linewidth = 2,label='Velocidad lineal medida')     
plt.plot(t,uRef,linewidth = 2,label='Velocidad lineal referencia')
plt.legend(loc='upper right')
plt.xlabel('Tiempo [s]')
plt.ylabel('Velocidad [m/s]')
plt.grid()

plt.subplot(212)
plt.plot(t,wMeas,linewidth = 2,label='Velocidad angular medida')     
plt.plot(t,wRef,linewidth = 2,label='Velocidad angular referencia')
plt.legend(loc='upper right')
plt.xlabel('Tiempo [s]')
plt.ylabel('Velocidad [rad/s]')
plt.grid()

plt.show()







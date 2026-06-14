# Diagrama de Flujo — Carro Autónomo

```mermaid
flowchart TD
    INICIO([Inicio del sistema]) --> SERIAL[Conectar Arduino vía Serial]
    SERIAL --> HILOS[Lanzar 4 hilos en paralelo]

    HILOS --> HC[Hilo Cámara]
    HILOS --> HS[Hilo Sensores]
    HILOS --> HCT[Hilo Control]
    HILOS --> HF[Hilo Flask Stream WiFi]

    %% HILO CAMARA
    HC --> CAP[Capturar frame]
    CAP --> DLIN[Detectar línea amarilla OpenCV + HSV]
    DLIN --> DARC[Detectar marcadores ArUco]
    DARC --> COLA{¿ArUco detectado y cola vacía?}
    COLA -->|Sí| ENCOLAR[Guardar comando en cola]
    COLA -->|No| ANOTAR
    ENCOLAR --> ANOTAR[Anotar frame con estado y datos]
    ANOTAR --> COMP[Compartir frame en memoria]
    COMP --> CAP

    %% HILO SENSORES
    HS --> ULTRA[Leer 3 sensores ultrasónicos]
    ULTRA --> DIST[Actualizar distancias Frente / Izq / Der]
    DIST --> ULTRA

    %% HILO CONTROL
    HCT --> P1{¿Obstáculo muy cerca?}
    P1 -->|Sí| STOP_CH[DETENER Anti-choque]
    STOP_CH --> P1

    P1 -->|No| P2{¿Línea visible?}
    P2 -->|Sí| NN[Red Neuronal MLP Calcula velocidades]
    NN --> MOT[Enviar velocidades al Arduino]
    MOT --> P1

    P2 -->|No| P3{¿Hay comando en cola?}

    P3 -->|STOP| PARAR[Detener 3 segundos]
    PARAR --> P1

    P3 -->|Intersección| GIRAR[Girar al 100% hasta reencontrar línea]
    GIRAR --> P1

    P3 -->|Sin comando| BUSCAR[Retroceder y oscilar buscando línea]
    BUSCAR --> P1

    %% HILO FLASK
    HF --> WEB[Servidor HTTP puerto 5000]
    WEB --> VID["video_feed Stream MJPEG"]
    WEB --> STA["status JSON con estado"]

    %% Estilos
    classDef hilo fill:#1a3a5c,stroke:#4a8abf,color:#ddd
    classDef accion fill:#1a2a1a,stroke:#4a8a4a,color:#ddd
    classDef decision fill:#2a1a1a,stroke:#8a4a4a,color:#ddd
    classDef inicio fill:#2a2a2a,stroke:#888,color:#ddd
    classDef web fill:#1a1a3a,stroke:#6a6abf,color:#ddd

    class HC,HS,HCT,HF hilo
    class CAP,DLIN,DARC,ENCOLAR,ANOTAR,COMP,ULTRA,DIST,NN,MOT,PARAR,GIRAR,BUSCAR,STOP_CH accion
    class P1,P2,P3,COLA decision
    class INICIO,SERIAL,HILOS inicio
    class WEB,VID,STA web
```

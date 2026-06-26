MODULE MainModule
! Proyecto: Sistema de paletizado de sacos. | TIA ROBOTICS.

! Historial de modificaciones:
! Fecha D-M-A | Ingeniero          | Descripción
! ------------|--------------------|------------------------------------------------------------------------------------------------------------------
! 18-06-2026  | Ivan Martinez      | Calibracion de robot y payload. 
! ----------------------------------------------------------------------------------------------------------------------------------------------------    
!
! Proyecto en GitGub: https://github.com/EdgarIvanMM/Botellones
!
! NOTA: REGISTRAR TODO CAMBIO REALIZADO PARA MANTENER TRAZABILIDAD.
!-----------------------------------------------------------------------------------------------------------------------------------------------------
    
    !ToolData.
    TASK PERS tooldata GARRA_ABB:=[TRUE,[[0,0,0],[1,0,0,0]],[79.8,[19.1,-21.3,300],[1,0,0,0],0,0,7.192]]; !Garra ABB. 
     
    !Wobj.
    TASK PERS wobjdata wobjTarimaDerecha:=[FALSE,TRUE,"",[[790,-1700,-800],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];      !Corresponde a pallet derecho del robot.
    TASK PERS wobjdata wobjTarimaDerechaPar:=[FALSE,TRUE,"",[[1990,-800,-800],[0,0,0,1]],[[0,0,0],[1,0,0,0]]];   !Corresponde a pallet derecho del robot.
    TASK PERS wobjdata wobjTarimaIzquierda:=[FALSE,TRUE,"",[[790,800,-800],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];      !Corresponde a pallet izquierdo del robot.
    TASK PERS wobjdata wobjTarimaIzquierdaPar:=[FALSE,TRUE,"",[[1990,1700,-800],[0,0,0,1]],[[0,0,0],[1,0,0,0]]]; !Corresponde a pallet izquierdo del robot.
    TASK PERS wobjdata wobjConveyor:=[FALSE,TRUE,"",[[0,0,-800],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];                 !Corresponde a conveyor.
    PERS wobjdata wobjPaletizado;                                                                                !Variable que hereda los valores de la tarima activa.

    !Robtargets
    !------------------- Posicion segura.
    CONST robtarget POS_Home:=[[1631.92,-17.73,2288.42],[0,-0.0207057,0.999786,0],[-1,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];        !Posicion home del robot
    !------------------- Para tomar sacos.
    CONST robtarget POS_AgarrarSacos:=[[1631.94,-17.73,1199.71],[0,0.000169586,1,0],[-1,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];      !Posicion para tomar sacos.
    CONST robtarget POS_EsperaSaco:=[[1631.94,-17.73,1411.58],[0,-0.0206799,0.999786,0],[0,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];   !Posicion para esperar sacos en conveyor.
    !------------------- Para dejar sacos.
    CONST robtarget POS_DejarHorizontal:=[[150,600,600],[0,0.715633,0.698477,0],[-1,0,0,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];           !Posicion para dejar saco con el giro horizontal en la cama IMPAR. 
    CONST robtarget POS_DejarVertical:=[[300,150,600],[0,0.000278638,1,0],[-1,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];                !Posicion para dejar saco con el giro vertical en la cama IMPAR.
    CONST robtarget POS_PAR_DejarVertical:=[[300,150,600],[0,1,-0.000281988,0],[-1,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];           !Posicion para dejar saco con el giro vertical en la cama PAR.
    CONST robtarget POS_PAR_DejarHorizontal:=[[150,600,600],[0,0.69849,-0.71562,0],[-1,0,0,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];        !Posicion para dejar saco con el giro horizontal en la cama PAR.
    VAR robtarget POS_Dejar;  !Variable robtarget que almacena coordenadas correspondientes a tarima derecha o izquierda segun corresponda.
    VAR robtarget POS_Actual; !Variable que almacena la posicion en donde se quedo el robot para el reinicio seguro.
    !------------------- Para reinicio seguro.
    CONST robtarget POS_SeguraDerecha:=[[1279.04,-1409.31,708.91],[0,0.715642,0.698467,0],[-1,0,0,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]]; !Posicion de zona segura de zona derecha del robot.
    CONST robtarget POS_SeguraIzquierda:=[[1279.04,1203.61,708.91],[0,0.715643,0.698466,0],[0,0,1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]]; !Posicion de zona segura de zona izquierda del robot.
    CONST robtarget POS_SeguraCentro:=[[2339.54,27.70,828.17],[0,-0.00670874,0.999977,0],[0,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];  !Posicion de zona segura de zona central del robot.
    
    !Variables de velocidad y aceleraciones.
    !-------------------- Velocidades.
    VAR speeddata vReinicioSeguro := [500, 500, 5000, 1000];   !Velocidad para movimientos de reinicio seguro.
    VAR speeddata vSinSacos      := [8000, 8000, 5000, 1000];  !Velocidad para movimientos sin sacos en herramienta.
    VAR speeddata vConSacos      := [8000, 8000, 5000, 1000];  !Velocidad para movimientos con sacos en herramienta.
    
    !------------------- Aceleraciones.
    VAR num AceleracionMax := 100;   !Variable que contiene la maxima aceleracion del robot.
    VAR num RampaMax := 100;         !Variable que contiene la maxima rampa de aceleracion.
    VAR num AceleracionSegura := 10; !Variable que contiene la aceleracion segura del robot.
    VAR num RampaSegura := 10;       !Variable que contiene la rampa segura del robot.
    
    !------------------- Zonedata
    VAR zonedata zSinSacos:=z200; !Zonedata para movimientos sin sacos.
    VAR zonedata zConSacos:=z200; !Zonedata para movimientos con sacos.    
    
    !Variables.
    !------------------ Variables de seguimiento.
    VAR bool PrimerCiclo := TRUE; !Se usa para saber el estado del inicio del paletizado.
    
    !------------------ Variables para configuracion inicial del paletizado
    VAR bool AmbasTarimas; !Bandera que almacena si el paletizado es en ambas lineas simultaneas o solo en una linea.
    VAR num LineaElegida;  !Variable que almacena la linea que eligio el operador. 
    VAR dnum CamaElegida;  !Variable que almacena la cama elegida por la cual comenzara el paletizado.
    
    !------------------ Variables de configuracion para paletizado.
    VAR num CamasTotales := 5;               !Camas totales que debe realizar el paletizado.
    VAR num AlturaSeguraConveyor := 1411.58; !Variable que almacena la altura de conveyor.  
    
    !------------------ Variables para las dimensiones de producto.
    VAR num AlturaSaco := 100; !Alamacena la altura del saco.
    VAR num AnchoSaco := 300;  !Almacena el ancho del saco.
    VAR num LargoSaco := 600;  !Almacena el largo del saco.
    
    !------------------ Variables de seguimiento.
    VAR num CamaActual;     !Almacena la cama en la que se encuentra el paletizado.
    VAR bool CamaPar;       !Almacena si es la cama actual del paletizado es par.
    VAR bool CamaImpar;     !Almacena si es la cama actual del paletizado es impar.
    VAR num AlturaSalida;   !Almacena la altura de salida del paletizado segun cama actual.
    VAR num AlturaActual;   !Almacena la altura del paletizado en todo momento.
    VAR num PosicionActual; !Contador de la posicion actual del paletizado.
    
    !Variables para posiciones.
    VAR num PosicionX := 0; !Almacena la posicion de -X- en el wobj de la tarima correspondiente.
    VAR num PosicionY := 0; !Almacena la posicion de -Y- en el wobj de la tarima correspondiente.
    VAR num PosicionZ := 0; !Almacena la posicion de -Z- en el wobj de la tarima correspondiente.
    
    !Para reinicio seguro
    VAR bool ZonaDerecha := FALSE;   !Almacena si el robot se quedo en zona derecha.
    VAR bool ZonaIzquierda := FALSE; !Almacena si el robot se quedo en zona izquierda.
    
    !Para trap.
    VAR triggdata ZonaSeguraPulso;          !Señal configurada para mandar que el robot esta en zona segura.
    VAR intnum IntZonaSegura;               !Variable intnum para rutina trap de señal en movimiento.
    VAR bool DisparosConfigurados := FALSE; !Almacena si los disparos de zona trap ya fueron configurados.
    
!-----------------------------------------------------------------------
                                                                        !-----------------------------------------------------------------------------------
    
    PROC Main()
        DesactivarHerramienta;              !Se reinician señales para iniciar con la herramienta apagada.
        IF PrimerCiclo = TRUE THEN          !Si es el primer ciclo aplicar configuraciones iniciales.
            ConfigurarDisparos;             !Se configuran disparos para las señales con trap.
            ConfiguracionInicial;           !Se aplican configuraciones aplicadas por operador.
            ReinicioSeguro;                 !Se ejecuta reinicio seguro.
        ENDIF
    
        WHILE TRUE DO !Se ejecuta el bucle siempre que no sea el primer ciclo con las configuraciones aplicadas.
            EstadoTarimas;  !Se evalua que las tarimas seleccionadas esten disponibles.
            ReinicioParametros; !Se reinician parametros. 
        
            WHILE CamaActual <= CamasTotales DO   !Bucle que se ejecuta siempre que la cama actual sea menor que el total de camas. 
                CalcularPosiciones; !Se calculan las posiciones.
                TomarSaco; !Se toman bolsas.
                Paletizar; !Se paletiza con los parametros leidos en la linea 100.
        ENDWHILE
        MoveJ Offs(POS_Home, 0, 0, -876.84), vSinSacos, zSinSacos, GARRA_ABB, \WObj:=wobjConveyor; !Al finalizar bucle de paletizado ir a home.
        FinalizarPaletizado; !Se reinician parametros y sucede el cambio de linea si fue configurado.
        ENDWHILE
    ENDPROC
    
    PROC ConfiguracionInicial()  !Configuraciones para el paletizado, esto es ingresado por el operador desde el TeachPendant.
        TipoPaletizado;                                                                     !Seleccion de tipo de paletizado (Ambas tarimas o solo 1).
        EleccionLineaProduccion;                                                            !Se selecciona la linea de produccion por la cual empezara o en la que paletizara.
        EleccionCama;                                                                       !Seleccion de la cama en la que iniciara paletizado. (1-14).
        EleccionPosicion;                                                                   !Seleccion de la posicion en la que se iniciara el paletizado (1-2).
    ENDPROC
    
    PROC TipoPaletizado() !Pregunta y gestiona la eleccion del tipo de paletizado 
        TPReadFK reg3, "Seleccione tipo de paletizado", "En ambas tarimas", "Solo en 1 tarima", stEmpty, stEmpty, stEmpty; !Pregunta en TeachPendant el tipo de paletizado.
        IF reg3 = 1 THEN           !Eleccion de paletizado en ambas tarimas.
            AmbasTarimas := TRUE;                                                                                          !Se cambia estado de la variable -AmbasTarimas- a verdadera.
            TPWrite "AMBAS TARIMAS";                                                                                       !Se escribe en TeachPendant la eleccion del operador.
        ENDIF
        
        IF reg3 = 2 THEN           !Eleccion de paletizado en solo una tarima.
            AmbasTarimas := FALSE;                                                                                         !Se cambia estado de la variable -AmbasTarimas- a falsa.
            TPWrite "SOLO UNA TARIMA";                                                                                     !Se escribe en TeachPendant la eleccion del operador.
        ENDIF
    ENDPROC
    
    PROC EleccionLineaProduccion() !Pregunta y gestiona la eleccion de la linea elegida.
        TPReadFK reg1, "Eleccion linea de produccion", "Linea 1", "Linea 2", stEmpty, stEmpty, stEmpty;  !Pregunta en TeachPendant la linea donde se paletizara.
        IF reg1 = 1 THEN           !Eleccion de paletizado en ambas tarimas.
            LineaElegida := 1;                                                     !Se cambia el valor de la variable -LineaElegida- a 1.
            TPWrite "LINEA 1 ......";                                              !Se escribe en TeachPendant la eleccion del operador.
        ENDIF
        
        IF reg1 = 2 THEN           !Eleccion de paletizado en ambas tarimas.
             LineaElegida := 2;                                                    !Se cambia el valor de la variable -LineaElegida- a 2.
             TPWrite "LINEA 2 ......";                                             !Se escribe en TeachPendant la eleccion del operador.
        ENDIF
    ENDPROC
    
     PROC EleccionCama() !Pregunta y gestiona la eleccion de la cama inicial elegida.
        TPReadDnum CamaElegida, "Cama inicial del paletizado. Si desea iniciar en cama 1, posicion 1, ingresar 0"; !Pregunta en TeachPendant la cama inicial del paletizado.
        !Se evalua la cama elegida (ingresada) por el operador.
        TEST CamaElegida
            CASE 0:  !Cuando el operador ingresa el numero 0, iniciar con parametros por default (Posicion 1, Cama 1).
                     CamaActual := 1;     !Variable de cama actual igualada a 1.
                     PosicionActual:= 1;  !Variable de posicion actual igualada a 1.
            CASE 1:  !Operador ingresa el numero 1.
                     CamaActual := 1;     !Variable de cama actual igualada a 1.
            CASE 2:  !Operador ingresa el numero 2.
                     CamaActual := 2;     !Variable de cama actual igualada a 2.
            CASE 3:  !Operador ingresa el numero 3.
                     CamaActual := 3;     !Variable de cama actual igualada a 3.
            CASE 4:  !Operador ingresa el numero 4.
                     CamaActual := 4;     !Variable de cama actual igualada a 4.
            CASE 5:  !Operador ingresa el numero 5.
                     CamaActual := 5;     !Variable de cama actual igualada a 5.
            DEFAULT: !Operador ingresa un numero no valido (mayor a 5).
                     TPWrite "VALOR INVALIDO"; !Se escribe en TeachPendant el error de numero.
                     EXIT;                     !PP Main
        ENDTEST
    ENDPROC
    
    PROC EleccionPosicion() !Pregunta y gestiona la eleccion de la posicion inicial elegida.
        IF CamaElegida = 0 THEN !Si operador ingreso el numero 0.
            TPWrite "Iniciando con parametros default"; !Mostrar en TeachPendant el error de numero.
        ENDIF
        
        IF CamaElegida > 0 THEN ! Si operador ingreso un numero mayor a 0
            TPReadFK reg2, "Posicion inicial del paletizado", "Posicion 1", "Posicion 2", "Posicion 3", "Posicion 4", "Posicion 5"; !Pregunta en TeachPendant la cama inicial del paletizado.
            !Se evalua la posicion elegida por el operador.
            TEST reg2
                CASE 1: !Operador selecciono el numero 1.
                        PosicionActual := 1; !Igualar a 1 la variable -PosicionActual-.
                CASE 2: !Operador selecciono el numero 2.
                        PosicionActual := 2; !Igualar a 2 la variable -PosicionActual-.
                CASE 3: !Operador selecciono el numero 3.
                        PosicionActual := 3; !Igualar a 3 la variable -PosicionActual-.
                CASE 4: !Operador selecciono el numero 4.
                        PosicionActual := 4; !Igualar a 4 la variable -PosicionActual-.
                CASE 5: !Operador selecciono el numero 5.
                        PosicionActual := 5; !Igualar a 5 la variable -PosicionActual-.
            ENDTEST
        ENDIF
    ENDPROC

    PROC ReinicioSeguro() !Gestiona el reinicio seguro evaluando posicion actual del robot.        
        POS_Actual := CRobT(\Tool:=GARRA_ABB \WObj:=wobj0);     !Leer posicion actual del robot.
    
        IF POS_Actual.trans.y <= 0 THEN    !Si la posicion actual del robot es menor o igual a 0, el reinicio correspondiente es el derecho.
            ZonaDerecha := TRUE;                            !Se cambia el valor de -ZonaDerecha- a verdadero.
            TPWrite "Reinicio seguro desde zona derecha";   !Se escribe en TeachPendant que comenzara el reinicio en zona derecha.
            ReinicioDerecho;                                !Se llama a PROC -ReincioDerecho.
        ELSEIF POS_Actual.trans.Y > 0 THEN !Si la posicion actual del robot es mayor a 0, el reinicio correspondiente es el izquierdo.
            ZonaIzquierda := FALSE;                         !Se cambia el valor de -ZonaIzquierda- a falso.
            TPWrite "Reinicio seguro desde zona izquierda"; !Se escribe en TeachPendant que comenzara el reinicio en zona derecha.
            ReinicioIzquierdo;                              !Se llama a PROC -ReincioIzquierdo.
        ENDIF
    ENDPROC
    
    PROC ReinicioDerecho() !Movimientos de robot para reinicio seguro desde zona derecha. 
        !Posicion central.
        IF POS_Actual.trans.y > -800 AND POS_Actual.trans.z >= 399.70 AND POS_Actual.trans.x < 1634.97 THEN    !Rango central. 
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home. 
        !Posicion atras de conveyor.
        ELSEIF POS_Actual.trans.x < 1634.97 AND POS_Actual.trans.y < -800 AND POS_Actual.trans.z < 424.80 THEN !Si la posicion en Z actual del robot es menor a 409.51. (409.51 corresponde a la altura del conveyor en la celda en base al wobj0.)
            TPWrite "Zona insegura, trasladando a zona segura derecha.";                            !Mostrar en TeachPendant que se encuentra en zona insegura.
            MoveL POS_SeguraDerecha, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobj0;                !Movimiento a zona segura derecha.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ELSEIF POS_Actual.trans.x < 1634.97 AND POS_Actual.trans.z > 424.80 THEN  !Si la posicion en Z actual del robot es mayor a 409.51.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        !Posicion despues de conveyor.
        ELSEIF POS_Actual.trans.x > 1634.97 AND POS_Actual.trans.z < 502.88 THEN
            TPWrite "Zona insegura central, trasladando a zona segura centro";                      !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_SeguraCentro, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobj0;                 !Movimiento a zona segura derecha.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ELSEIF POS_Actual.trans.x > 1634.97 AND POS_Actual.trans.z > 502.88 THEN
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ENDIF
    ENDPROC
    
    PROC ReinicioIzquierdo() !Movimientos de robot para reinicio seguro desde zona izquierda. 
        !Posicion central.
        IF POS_Actual.trans.y > -800 AND POS_Actual.trans.z >= 399.70 AND POS_Actual.trans.x < 1634.97 THEN  !Rango central. 
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home. 
        !Posicion atras de conveyor.
        ELSEIF POS_Actual.trans.x < 1634.97 AND POS_Actual.trans.y < -800 AND POS_Actual.trans.z < 424.80 THEN   !Si la posicion en Z actual del robot es menor a 409.51. (409.51 corresponde a la altura del conveyor en la celda en base al wobj0.)
            TPWrite "Zona insegura, trasladando a zona segura izquierda.";                          !Mostrar en TeachPendant que se encuentra en zona insegura.
            MoveL POS_SeguraIzquierda, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobj0;              !Movimiento a zona segura derecha.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ELSEIF POS_Actual.trans.x < 1634.97 AND POS_Actual.trans.z > 424.80 THEN !Si la posicion en Z actual del robot es mayor a 409.51.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        !Posicion despues de conveyor.
        ELSEIF POS_Actual.trans.x > 1634.97 AND POS_Actual.trans.z < 502.88 THEN
            TPWrite "Zona insegura central, trasladando a zona segura centro";                      !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_SeguraCentro, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobj0;                 !Movimiento a zona segura derecha.
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ELSEIF POS_Actual.trans.x > 1634.97 AND POS_Actual.trans.z > 502.88 THEN
            TPWrite "Zona segura, trasladando a home";                                              !Mostrar en TeachPendant que se esta moviendo a home.
            MoveL POS_Home, vReinicioSeguro, FINE, GARRA_ABB, \WObj:=wobjConveyor;                  !Movimiento a la posicion de home.
        ENDIF
    ENDPROC
    
    PROC EstadoTarimas() !Evalua el estado de las tarimas de ambos lados, se recibe señal de PLC cuando ambas esten en condiciones optimas.
        !Condiciones para tarima lista:
        ! 1. Tarima esta puesta en darsena correspondiente. (La ve el sensor).
        ! 2. El transportador de la estiba esta detenido.
        ! 3. Señal de estiba terminada no se ha enviado. (Del robot a PLC).
        
        TEST LineaElegida
            CASE 1: !WaitDI AVISO_LINEA1_LISTA, 1;
                    !wobjPaletizado := wobjTarimaDerecha;       !Asignacion de wobjTarimaDerecha a la variable principal que hereda wobjPaletizado.
                    TPWrite "Paletizando en lado derecho";
            CASE 2: !WaitDI AVISO_LINEA2_LISTA, 1;
                    !wobjPaletizado := wobjTarimaIzquierda;     !Asignacion de wobjTarimaIzquierda a la variable principal que hereda wobjPaletizado.
                    TPWrite "Paletizando en lado izquierdo";
        ENDTEST
    ENDPROC
    
    PROC CalcularPosiciones() !Lectura de las posiciones calculadas.
        SeleccionCama;                                              !Lectura de cama correspondiente.
        CalcularPosicion;                                           !Lectura de posiciones correspondiente.
    ENDPROC
    
     PROC SeleccionCama() !Calcula la cama que corresponde.
        IF CamaActual MOD 2 = 0 THEN  !Si la cama actual corresponde a PAR.
            CamaPar := TRUE;                                               !La bandera CamaPar cambia su estado a TRUE.
            IF LineaElegida = 1 THEN  !Evalua si la linea elegida es la 1.
                wobjPaletizado := wobjTarimaDerechaPar;     !La variable de -wobjPaletizado- hereda los parametros del -wobjTarimaDerechaPar-. 
            ELSEIF LineaElegida = 2 THEN !Evalua si la linea elegida es la 2.
                wobjPaletizado := wobjTarimaIzquierdaPar;   !La variable de -wobjPaletizado- hereda los parametros del -wobjTarimaIzquierdaPar-. 
            ENDIF
            PosicionZ := (CamaActual + 3) * AlturaSaco;     !Calculo de la poscion en Z para dejar.
        ELSEIF CamaActual MOD 2 > 0 THEN !Si la cama actual correesponde a IMPAR.
            CamaImpar := TRUE;                              !La bandera CamaPar cambia su estado a TRUE.
            IF LineaElegida = 1 THEN !Evalua si la linea elegida es la 1.
                wobjPaletizado := wobjTarimaDerecha;        !La variable de -wobjPaletizado- hereda los parametros del -wobjTarimaDerecha-.
            ELSEIF LineaElegida = 2 THEN !Evalua si la linea elegida es la 2.
                wobjPaletizado := wobjTarimaIzquierda;      !La variable de -wobjPaletizado- hereda los parametros del -wobjTarimaIzquierda-.
            ENDIF
            PosicionZ := (CamaActual + 3) * AlturaSaco;     !Calculo de la poscion en Z para dejar.
        ENDIF
    ENDPROC
    
    PROC CalcularPosicion()  !Proc en donde se calculan las posiciones dependiendo la posicion en la que se encuentra el paletizado.
        !Se testea la posicion actual
        TEST PosicionActual
        CASE 1: ! Cuando corresponde a la primer posicion.
                IF CamaImpar = TRUE AND CamaPar = FALSE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_DejarHorizontal;  !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_DejarHorizontal.
                ELSEIF CamaImpar = FALSE AND CamaPar = TRUE THEN !Evalua si la cama actual es PAR.
                    POS_Dejar := POS_PAR_DejarHorizontal; !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_PAR_DejarHorizontal.
                ENDIF
                PosicionX := 0;                    !Posicion X se iguala a 0.
                PosicionY := 0;                    !Posicion Y se iguala a 0.
        CASE 2: ! Cuando corresponde a la segunda posicion.
                IF CamaImpar = TRUE AND CamaPar = FALSE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_DejarHorizontal;  !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_DejarHorizontal.
                ELSEIF CamaImpar = FALSE AND CamaPar = TRUE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_PAR_DejarHorizontal; !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_PAR_DejarHorizontal.
                ENDIF
                PosicionX := AnchoSaco;            !Posicion X se iguala al ancho del saco.
                PosicionY := 0;                    !Posicion Y se iguala a 0.
        CASE 3: ! Cuando corresponde a la tercera posicion.
                IF CamaImpar = TRUE AND CamaPar = FALSE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_DejarHorizontal;  !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_DejarHorizontal.
                ELSEIF CamaImpar = FALSE AND CamaPar = TRUE THEN !Evalua si la cama actual es PAR.
                    POS_Dejar := POS_PAR_DejarHorizontal; !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_PAR_DejarHorizontal.
                ENDIF
                PosicionX := AnchoSaco * 2;        !Posicion X se iguala al ancho del saco multiplicado por 2.
                PosicionY := 0;                    !Posicion Y se iguala a 0.
        CASE 4: ! Cuando corresponde a la cuarta posicion.
                IF CamaImpar = TRUE AND CamaPar = FALSE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_DejarVertical;  !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_DejarHorizontal.
                ELSEIF CamaImpar = FALSE AND CamaPar = TRUE THEN !Evalua si la cama actual es PAR.
                    POS_Dejar := POS_PAR_DejarVertical; !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_PAR_DejarVertical.
                ENDIF
                PosicionX := 0;                    !Posicion X se iguala a 0.
                PosicionY := 0;                    !Posicion Y se iguala a 0.
        CASE 5: ! Cuando corresponde a la quinta posicion.
                IF CamaImpar = TRUE AND CamaPar = FALSE THEN !Evalua si la cama actual es IMPAR.
                    POS_Dejar := POS_DejarVertical;  !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_DejarHorizontal.
                ELSEIF CamaImpar = FALSE AND CamaPar = TRUE THEN !Evalua si la cama actual es PAR.
                    POS_Dejar := POS_PAR_DejarVertical; !La variable de tipo robtarget POS_Dejar hereda las coordenadas del robtarget POS_PAR_DejarVertical.
                ENDIF
                PosicionX := LargoSaco;            !Posicion X se iguala al largo del saco.
                PosicionY := 0;                    !Posicion Y se iguala a 0.
        DEFAULT:
        ENDTEST
    ENDPROC
    
     PROC TomarSaco() !Proceso de la toma de saco.
        LlegadaConveyor;                                                            !Movimientos de llegada al conveyor.
        !WaitDI Saco_EnPosicion, 1;                                                 !Espera de saco en posicion para ser tomado. (Recibe de PLC).
        MoveL POS_AgarrarSacos, vSinSacos, fine, GARRA_ABB, \WObj:= wobjConveyor;   !Movimiento a la posicion de tomar saco.
        !AccSet AceleracionMax, RampaSegura;                                         !Ajuste de parametro de aceleracion y rampa.
        ActivarHerramienta;                                                         !Activa la garra (cierra garras, placas y baja plato).
        !WaitTime 0.5;                                                               !Esperar 0.5 segundo en posicion.
        !GripLoad CargaBolsas;                                                      !Se activa carga de 25kg.
        SalidaConveyor;                                                             !Movimientos para la salida de conveyor.
    ENDPROC
    
    PROC LlegadaConveyor() !Movimientos para llegar a la zona del conveyor.
         IF AlturaActual <= AlturaSeguraConveyor THEN   !Cuando la cama actual sea menor o igual a la altura segura del conveyor.
            MoveJ POS_EsperaSaco, vSinSacos, zSinSacos, GARRA_ABB, \WObj:= wobjConveyor;       !Movimiento a robtarget -PosicionEsperaSaco-.
            !MoveL ZonaSegura, vSinBolsas, zSinBolsas, bolseador, \WObj:= wobjMesa;            !Movimeinto a zona segura. (Robtarget mas cercano al saco), Se evita esperar muy arriba las bolsas.
         ELSEIF AlturaActual > AlturaSeguraConveyor THEN !Cuando la cama es mayor a 5 pero menor a 12.
            MoveJ Offs(POS_AgarrarSacos, 0, 0, AlturaSalida -1042.99), vSinSacos, zSinSacos, GARRA_ABB, \WObj:= wobjConveyor;  !Movimiento de offset a robtarget -AgarrarBolsas-, el cambio solo sucede en Z, tomando de referencia altura actual del paletizado. (-250.67 es la diferencia que hay entre robtargets -AgarrarBolsas- y -Dejar- para evitar movimientos en diagonal de tarima a mesa). 
            MoveL POS_EsperaSaco, vSinSacos, zSinSacos, GARRA_ABB, \WObj:= wobjConveyor;                                       !Movimeinto a zona segura. (Robtarget mas cercano al saco), Se evita esperar muy arriba el saco.
         ENDIF
    ENDPROC
    
    PROC SalidaConveyor()
        !AccSet AceleracionSegura, RampaMax;
        IF AlturaActual <= AlturaSeguraConveyor THEN   !Cuando la cama actual sea menor o igual a la altura segura del conveyor. 
            TriggL Offs(POS_EsperaSaco, 0, 0, 0), vConSacos, ZonaSeguraPulso, zConSacos, GARRA_ABB, \WObj:= wobjConveyor; !Movimiento triggl para mandar señal de zona segura mientras se mueve.
            !MoveL PosicionEsperaBolsas, vConBolsas, zConBolsas, bolseador, \WObj:= wobjMesa; !Movimiento hacia robtarget -PosicionEsperaBolsas- esta altura es la adecuada para librar mesa de tomado junto al sensor contador de bolsas.
        ELSEIF AlturaActual > AlturaSeguraConveyor THEN !Cuando la cama actual es mayor a 5.
            TriggL Offs(POS_EsperaSaco, 0, 0, 0), vConSacos, ZonaSeguraPulso, zConSacos, GARRA_ABB, \WObj:= wobjConveyor; !Movimiento triggl para mandar señal de zona segura mientras se mueve.
            MoveL Offs(POS_AgarrarSacos, 0, 0, AlturaSalida), vConSacos, zConSacos, GARRA_ABB, \WObj:= wobjConveyor; !Movimiento offset a robtarget -AgarrarBolsas- con el cambio en Z, se suma el valor actual de la variable AlturaSalida. 
        ENDIF
    ENDPROC
    
    PROC Paletizar() !Gestiona movimientos de la llegada a tarima y dejar. 
        !AccSet AceleracionSegura,RampaMax;  !Ajuste de aceleracion. (aceleracion normal, maximo rendimiento). 
        LlegadaTarima;                      !Movimientos para la llegada a tarima.
        MovimientosDejar;                   !Movimientos para dejar bolsas en tarima.
    ENDPROC
    
    PROC LLegadaTarima() !Movimientos para llegada a tarima corresondiente. 
        IF AlturaActual <= AlturaSeguraConveyor THEN !Si la cama actual es menor o igual a la altura segura del conveyor.
            MoveJ Offs(POS_Dejar, PosicionX, PosicionY, AlturaSeguraConveyor - 600), vConSacos, zConSacos, GARRA_ABB, \WObj:= wobjPaletizado; !Movimiento a salida con altura de la segura del conveyor.
        ELSEIF AlturaActual > AlturaSeguraConveyor THEN !Si la cama actual es mayor a la altura segura del conveyor.
            MoveJ Offs(POS_Dejar, PosicionX, PosicionY, PosicionZ + AlturaSalida), vConSacos, zConSacos, GARRA_ABB, \WObj:= wobjPaletizado; !Movimiento a salida con altura de la tarima actual.
        ENDIF
    ENDPROC
    
    PROC MovimientosDejar() !Movimientos e instrucciones para dejar saco en tarima. 
        MoveL Offs(POS_Dejar, PosicionX, PosicionY, PosicionZ), vConSacos, fine, GARRA_ABB, \WObj:= wobjPaletizado; !Movimiento para dejar saco en posicion requerido.
        DesactivarHerramienta; !Desactiva herramienta (abre garras, placa y sube plato).
        !WaitTime 0.5;          !Espera
        GripLoad load0;        !Se configura la carga en 0.
        SalidaTarima;          !Movimientos necesarios oara salida de tarima.
        ActualizarProgreso;    !Se actualiza posicion y cama.
    ENDPROC
    
    PROC SalidaTarima() !Movimientos para salida de tarima.
        IF AlturaActual <= AlturaSeguraConveyor THEN    !Si la cama actual es menor o igual a la altura segura de conveyor.
            MoveL Offs(POS_Dejar, PosicionX, PosicionY, AlturaSeguraConveyor - 600), vConSacos, zConSacos, GARRA_ABB, \WObj:= wobjPaletizado; !Movimiento a la altura segura de conveyor.
        ELSEIF AlturaActual > AlturaSeguraConveyor THEN !Si la cama actual es mayor a la altura segura conveyor.
             MoveL Offs(POS_Dejar, PosicionX, PosicionY, PosicionZ + AlturaSalida), vConSacos, zConSacos, GARRA_ABB, \WObj:= wobjPaletizado;  !Movimiento a la altura de paltizado actual. 
        ENDIF
        AlturaSalida := PosicionZ + AlturaSaco * 2; !Se actualiza valor de la altura de la salida.
    ENDPROC
    
    PROC ActualizarProgreso()  !Proc que actualiza las variales de seguimiento del paletizado.
        Incr PosicionActual; !Incrementa el valor de la variable de la posicion.
        IF PosicionActual > 5 THEN !Si la posicion actual es mayor a 5, cambio de cama.
            Incr CamaActual;                            !Incrementa el valor en 1 de la cama actual.
            AlturaActual := CamaActual * AlturaSaco;    !Cambia el valor de la altura actual del paletizado.
            PosicionActual := 1;                        !Se reinicia la variable de la posicion actual a 1.
            CamaPar := FALSE;                           !Se reinicia valor de la bandera cama par.
            CamaImpar := FALSE;                         !Se reinicia valor de la bandera cama impar.
            PosicionX := 0;                             !Se reinicia valor de la posicion en x.
            PosicionY := 0;                             !Se reinicia valor de la posicion en y.
        ENDIF
        !Mostrar seguimiento en teach pendant.
        TPWrite "Posicion actual: " \ num := PosicionActual;
        TPWrite "Cama actual: " \ num := CamaActual;
        TPWrite "Altura actual: " \ num := AlturaActual;
    ENDPROC
    
    PROC ActivarHerramienta() !Gestiona todas las activaciones de salidas digitales para CERRAR garra. (Abre garra, plato y placas).
            !Reset Local_Cerrar_Garras_DO4;                       !Reset de señal de garra cerrada.
            PulseDO \PLength:=1.5, Local_Cerrar_Placas_DO2;       !Pulso para cerrar placas.
            WaitDI Local_Placa_Der_Cerrada_DI4, 1;                !Esperar retro que indica que se cerraron las placas.
            PulseDO \PLength:=0.8, Local_Cerrar_Garras_DO4;       !Pulso para cerrar garras.
            WaitDI Local_Garra_Der_Cerrada_DI8, 1;                !Esperar retro que indica que se cerraron las garras.
            PulseDO \PLength:=0.8, Local_Bajar_Plato_DO8;         !Pulso para subir plato.
            WaitDI Local_Plato_Abajo_DI10, 1;                     !Esperar retro que indica que el plato ya subio.
            !SetDO Local_Cerrar_Garras_DO4, 1;                    !Setear 
    ENDPROC
    
    PROC DesactivarHerramienta() !Gestiona todas las activaciones de salidas digitales para ABRIR garra. (Abre garra, plato y placas).
            !Reset Local_Abrir_Garras_DO3;                        !Resetar la señal de abrir garras.
            PulseDO \PLength:=1.5, Local_Abrir_Garras_DO3;        !Pulso para abrir garras.
            WaitDI Local_Garra_Der_Abierta_DI5, 1;                !Esperar retro que indica que se abrieron garras.
            PulseDO \PLength:=0.8, Local_Abrir_Placas_DO1;        !Pulso para abrir placas.
            WaitDI Local_Placa_Der_Abierta_DI3, 1;                !Esperar retro que indica que se abrieron las placas.
            PulseDO \PLength:=0.8, Local_Subir_Plato_DO7;         !Pulso para subir plato.
            WaitDI Local_Plato_Arriba_DI9, 1;                     !Esperar retro que indica que el plato ya subio.
            !SetDO Local_Abrir_Garras_DO3, 1;                     !Setear la señal de abrir garras.
    ENDPROC
    
    PROC ReinicioParametros() !Proc que reincia las variables necesarias para el reincio del procedimiento.
        PosicionZ := CamaActual + 3 * AlturaSaco; !Se calcula la posicionZ, sumando 3 a la cama actual multiplicada por la altura del saco. 
    ENDPROC
    
    PROC FinalizarPaletizado() !Gestiona la finalizacion del paletizado en cualquiera de las dos lineas.
        !Setear 0 en administrador producto.
        IF LineaElegida = 1 THEN  !Si la linea elegida y activa es la 1.
            !PULSEDO TARIMA_TERMINADA1;
        ELSEIF LineaElegida = 2 THEN  !Si la linea elegida y activa es la 2.
            !PulseDO TARIMA_TERMINADA2;
        ENDIF
        
        IF AmbasTarimas = TRUE THEN !Si el tipo de paletizado es en ambas tarimas.
            CambioDeLinea; !Llamar a proc encargado de hacer el cambio de linea.
        ENDIF
        
        CamaActual := 1; !Se reinicia el valor de la cama actual a 1.
        PosicionActual := 1; !Se reinicia el valor de la posicion actual a 1.
        TPWrite "Altura final: " \ num := AlturaActual; !Se muestra en TeachPendant la altura final que tuvo el paletizado.
        TPWrite "Paletizado finalizado"; !Se indica en TeachPendant que ya se termino el paletizado.
        PrimerCiclo := FALSE; !Se cambia el valor de la bandera PrimerCiclo a FALSO. 
    ENDPROC
    
    PROC CambioDeLinea()  !Proc encargado de gestionar el cambio de linea.
        IF LineaElegida = 1 THEN !Si la linea actual elegida y activa es 1.
            LineaElegida := 2; !Cambiar a 2.
            TPWrite "Cambio a linea 2"; !Indicar en TeachPendant el cambio de linea de produccion.
        ELSEIF  LineaElegida = 2 THEN !Si la linea actual elegida y activa es 2.
            LineaElegida := 1; !Cambiar a 1.
            TPWrite "Cambio a linea 1"; !Indicar en TeachPendant el cambio de linea de produccion.
        ENDIF
    ENDPROC
    
    PROC ConfigurarDisparos() !Configuracion de los disparos (trap para enviar pulsos en movimiento).
        IF DisparosConfigurados = TRUE THEN !Bandera que indica si ya se realizo la configuracion de los disparos en verdadero.
            IDelete IntZonaSegura; !Se elimina el disparo para reiniciar.
        ENDIF
        
        ! Rack izquierdo 
        CONNECT IntZonaSegura WITH ZonaSeguraTrap; !Se conecta la rutina trap a la funcion del pulso. 
        TriggInt ZonaSeguraPulso, 15, IntZonaSegura; !Configuracion del Trigg.
        
        ! Levantamos la bandera.
        DisparosConfigurados := TRUE; !Cambio de estado de la bandera de disparos configurados.
    ENDPROC
    
    TRAP ZonaSeguraTrap   !Rutina TRAP que genera el pulso de 1 segundo.
        !PulseDO ABB_FORMADOR_ARRIBA;
        PulseDO \PLength := 1.0, Local_IO_0_DO5;
    ENDTRAP
    
!                                                                  © 2026 TIA ROBOTICS S.A. de C.V. 
!                                                                   Todos los derechos reservados.
!                                               Este código es confidencial y de uso exclusivo de TIA ROBOTICS S.A. de C.V.
!                                        Queda prohibida su copia, distribución o modificación sin autorización expresa por escrito.
!                                                            https://tiasa.org.mx | @tia-robotics.com 
ENDMODULE
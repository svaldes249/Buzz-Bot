# Buzz-Bot
Desarrollo de un robot autoequilibrado mediante un controlador PID, sensores inerciales y motores DC.
## Integrantes
* **Pilar Zapata**
* **Felipe Medina**
* **Joaquín Sansur**
* **Sebastián Valdés**
## Información Académica
* **Institución:** Universidad de Chile
* **Facultad:** Facultad de Ciencias Físicas y Matemáticas (FCFM)  
* **Departamento:** Departamento de Ingeniería Mecánica (DIMEC)
* **Laboratorio:** LEMUR (Laboratorio de Mecatrónica y Robótica)
* **Asignatura:** ME4250 Mecatrónica (Semestre 2026-2)
## Descripción del Proyecto

Buzz-Bot es un mini robot autobalancín inspirado en la nave espacial de Buzz Lightyear, personaje de la película *Toy Story*. El proyecto busca integrar un diseño inspirado en dicha nave con un sistema de equilibrio dinámico sobre dos ruedas, mediante el uso de sensores, motores y un controlador PID (Proporcional-Integral-Derivativo).

El prototipo funciona como un péndulo invertido, utilizando un sensor inercial (IMU) para medir continuamente su inclinación respecto a la posición vertical. Esta información es procesada por un Arduino UNO, que ejecuta el algoritmo de control y envía las señales correspondientes al driver de motores para regular la velocidad y el sentido de giro de los actuadores, corrigiendo las desviaciones y buscando mantener el equilibrio.

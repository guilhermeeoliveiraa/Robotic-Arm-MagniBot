# Braço Robótico MagniBot

## Equipe:

- João Guilherme dos Santos Oliveira
- Euclides Benício Oliveira
- Felipe Luiz de Lima

## Demonstração

[![Demonstração do projeto](https://img.youtube.com/vi/jm_izVfQC_s/0.jpg)](https://www.youtube.com/watch?v=jm_izVfQC_s)

## Diagrama de Blocos

Ferramenta utilizada: [Draw.io](https://app.diagrams.net/)

![Diagrama de Blocos](doc/Diagrama_de_Blocos.png)

## Esquemático

Ferramenta utilizada: [EasyEDA](https://easyeda.com/)

![Esquemático](doc/Esquematico.png)

## Digital Twin

![Digital Twin](doc/Digital_Twin.png)

## Como executar

### 1. Instalação e configuração da ESP-IDF

Instale e configure o ambiente de desenvolvimento ESP-IDF da Espressif, necessário para compilar e gravar o firmware no ESP32-S3.

Documentação oficial: [ESP-IDF – Get Started](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/index.html).

Após a instalação, abra o terminal ESP-IDF e verifique se o ambiente está configurado:

    idf.py --version

### 2. Instalação das dependências Python

Instale o Python e as bibliotecas necessárias para executar o Digital Twin:

    pip install pyvista numpy pyserial

Bibliotecas utilizadas:

- `pyvista`: renderização e visualização 3D do braço robótico.
- `numpy`: operações matemáticas e manipulação de dados.
- `pyserial`: comunicação serial com o ESP32-S3.
- `threading`, `queue` e `time`: bibliotecas nativas do Python.

### 3. Build do firmware

Compile o firmware do projeto utilizando a ESP-IDF:

    idf.py build

### 4. Gravação do firmware

Conecte o ESP32-S3 ao computador e grave o firmware na placa:

    idf.py -p [PORTA_COM] flash

Substitua `COM3` pela porta serial correspondente ao ESP32-S3.

### 5. Execução do Digital Twin

Com o ESP32-S3 conectado ao computador, altere a variável SERIAL_PORT no arquivo Digital_Twin.py para a porta serial correspondente e, em seguida, execute o programa:  

    python Digital_Twin.py

O Digital Twin estabelecerá uma comunicação serial com o ESP32-S3 para receber os dados de telemetria e atualizar a representação virtual do braço robótico em tempo real.

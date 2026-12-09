# Bancada de Vibração para Teste de Frequência de Ressonância de Sistema Embarcado Experimental

Repositório oficial contendo o firmware embarcado e os registros experimentais (logs) desenvolvidos para o Trabalho de Conclusão de Curso (TCC) apresentado ao curso de **Bacharelado em Ciência e Tecnologia (BICT)** da **Universidade Federal do Maranhão (UFMA)**.

* **Autores:** Maria Carolina de Paiva Santos e Wesley Ferreira Costa
* **Orientador:** Prof. Dr. Luis Claudio de Oliveira Silva
* **Instituição:** Universidade Federal do Maranhão (UFMA) — Centro de Ciências Exatas e Tecnologia (CCET)
* **Ano:** 2026

---

## Sobre o Projeto

Este projeto consiste no desenvolvimento de uma bancada experimental de vibração de baixo custo baseada no mecanismo de **garfo escocês (*Scotch yoke*) acoplado a um came excêntrico** ($e = 0{,}5\text{ mm}$), destinada a ensaios de caracterização dinâmica e identificação da faixa de frequência de ressonância em placas de circuito impresso (PCIs) de sistemas embarcados para foguetes acadêmicos (*aviônica* e *payload*).

O sistema realiza a excitação mecânica controlada por meio de um motor CC 775 acionado via ponte H (L298N) e compara simultaneamente os sinais de aceleração captados por dois sensores inerciais (MPU-92.65) fixados na mesa vibratória (referência) e no dispositivo sob ensaio (DUT).

---

## Estrutura do Repositório

```text
├── firmware/
│   └── etapa_I.ino          # Código-fonte completo do firmware embarcado (ESP32 / FreeRTOS)
├── logs_ensaios/
│   └── ...                  # Registros brutos e consolidados das varreduras de frequência (1 Hz, 3 Hz, 6 Hz e 9 Hz)
└── README.md                # Documentação geral do repositório

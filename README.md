# Controle Fuzzy-PD para Orientação de Painel Solar

Projeto de um sistema de controle em malha fechada utilizando lógica Fuzzy-PD para o posicionamento angular de um painel fotovoltaico de eixo único.

## Descrição da Aplicação

Um rastreador solar de eixo único ajusta a inclinação de um módulo fotovoltaico ao longo do dia para acompanhar o movimento aparente do Sol no sentido Leste–Oeste (0° a 180°). Em instalações fixas, a incidência perpendicular ocorre apenas durante uma fração do dia, o que limita o aproveitamento energético. O alinhamento contínuo com o ângulo de referência busca maximizar a captação de irradiância direta.

O posicionamento da estrutura configura um problema clássico de controle em malha fechada. Devido à massa do painel e à redução do atuador linear, o conjunto apresenta inércia mecânica e não responde instantaneamente ao comando: acionamentos excessivos tendem a gerar sobressinal e oscilações, enquanto esforços baixos tornam a acomodação lenta. Como o equipamento opera exposto ao tempo, perturbações como rajadas de vento e variações de atrito desviariam a posição em malha aberta. A lógica fuzzy foi escolhida por lidar bem com não linearidades difíceis de modelar com exatidão, traduzindo o comportamento desejado em regras linguísticas.

## Definição do Sistema

- **Variável controlada (θ):** ângulo de inclinação da placa solar, na faixa de 0° a 180°.
- **Variável manipulada (u):** sinal de acionamento do motor via PWM, na faixa de 0% a 100%.
- **Sensor:** inclinômetro acoplado ao eixo de rotação para leitura contínua do ângulo real do painel.
- **Atuador:** atuador elétrico linear responsável por aplicar força mecânica na estrutura até o ângulo alvo.
- **Perturbações (d):** rajadas de vento, condições climáticas adversas e acúmulo de folhas ou sujeira que alteram o atrito e a carga no eixo.
- **Pontos de operação (*Set Points*):** 30° (manhã), 90° (meio-dia) e 150° (tarde).

## Modelagem e Calibração da Planta

A dinâmica da estrutura é aproximada por um modelo discreto de primeira ordem (escolhido com base no arquivo disponibilizado e mostrado em aula):

$$
\theta[k] = a \cdot \theta[k-1] + b \cdot u[k] - d_{\mathrm{vento}}[k]
$$

O coeficiente de retenção foi fixado em $a = 0,9$ (escolhido com base no material do Samuel), representando uma resposta moderada em que o painel conserva 90% do estado anterior a cada passo de amostragem.

O ganho do atuador ($b$) foi determinado pela condição de regime permanente no *set point* médio ($SP_{\mathrm{med}} = 90^\circ$), assumindo o atuador operando no centro da faixa ($u_{\mathrm{med}} = 50\%$) sob uma perturbação nominal constante de $d = 1^\circ$ por passo. Com $\theta[k] = \theta[k-1] = SP_{\mathrm{med}}$:

$$
SP_{\mathrm{med}} = a \cdot SP_{\mathrm{med}} + b \cdot u_{\mathrm{med}} - d
$$

$$
b = \frac{(1 - a) \cdot SP_{\mathrm{med}} + d}{u_{\mathrm{med}}}
$$

Substituindo os parâmetros adotados:

$$
b = \frac{(1 - 0,9) \cdot 90 + 1}{50} = 0,2
$$

A equação discretizada da planta simulada resulta em:

$$
\theta[k] = 0,9 \cdot \theta[k-1] + 0,2 \cdot u[k] - d
$$

## Projeto do Controlador Fuzzy-PD

O controlador utiliza duas entradas — erro ($\varepsilon$) e variação do erro ($\Delta\varepsilon$) — e gera o sinal de atuação ($u$) de 0% a 100%.

- **Erro:** $\varepsilon = PV - SP = \theta_{\mathrm{atual}} - \theta_{\mathrm{ref}}$
- **Variação do erro:** $\Delta\varepsilon = \varepsilon_{\mathrm{atual}} - \varepsilon_{\mathrm{anterior}}$ (para um *set point* fixo, equivale a $\theta[k] - \theta[k-1]$)

### Universo de Discurso e Tolerância do Erro

Os limites teóricos do erro são obtidos por $\varepsilon_{\max} = PV_{\max} - SP_{\min}$ e $\varepsilon_{\min} = PV_{\min} - SP_{\max}$. Considerando a faixa completa de operação do painel (0° a 180°), o universo de discurso do erro foi definido em $[-180^\circ, +180^\circ]$.

A tolerância angular foi estabelecida em $\varepsilon_{\mathrm{tol}} = \pm 2^\circ$. Pela relação do cosseno aplicada à irradiância direta em módulos fotovoltaicos planos (Duffie & Beckman, 2013), um desalinhamento de 2° produz perda óptica inferior a 0,07% ($\cos(2^\circ) \approx 0,9994$), preservando a eficiência de geração sem submeter o atuador a acionamentos constantes por desvios desprezíveis.

### Universo de Discurso e Tolerância da Variação do Erro

Para um *set point* constante, subtraindo $\theta[k-1]$ da equação calibrada da planta, obtém-se a variação angular por passo:

$$
\Delta\varepsilon = \theta[k] - \theta[k-1] = -0,1 \cdot \theta[k-1] + 0,2 \cdot u[k] - d
$$

Avaliando os limites físicos de operação:

- **Maior subida possível:** com $\theta[k-1] = 0^\circ$, $u[k] = 100\%$ e $d = 0^\circ$, tem-se $\Delta\varepsilon_{\max} = +20^\circ$.
- **Maior queda possível:** com $\theta[k-1] = 180^\circ$, $u[k] = 0\%$ e $d = 1^\circ$, tem-se $\Delta\varepsilon_{\min} = -19^\circ$.

Para manter a simetria do universo de discurso com margem para rajadas mais fortes, adotou-se o intervalo $[-20^\circ, +20^\circ]$. A tolerância da variação do erro foi definida em $\Delta\varepsilon_{\mathrm{tol}} = \pm 0,2^\circ$ com base em dois critérios: pela própria sensibilidade da planta ($b = 0,2^\circ/\%$), um ajuste mínimo de 1% no sinal de controle produz uma variação angular de $0,2^\circ$ por passo; e, do ponto de vista de instrumentação, inclinômetros MEMS de 10 bits operando em $\pm 2g$ (sensibilidade de $3,9\text{ mg/LSB}$) apresentam resolução angular próxima de $\arcsin(0,0039) \approx 0,22^\circ$ (Fisher, 2010), evitando que variações de quantização do sensor disparem correções desnecessárias.

### Inferência e Defuzzificação

As entradas são mapeadas em cinco conjuntos linguísticos (`MN`, `PN`, `ZE`, `PP` e `MP`), com funções triangulares na região central delimitadas pelas tolerâncias e trapezoidais nos extremos. A saída utiliza cinco funções triangulares distribuídas entre 0% e 100% (`MB`, `B`, `M`, `A` e `MA`). A inferência segue o método de Mamdani (operador mínimo para regras do tipo E e máximo para agregação) e a defuzzificação é feita pelo método do centroide, com saturação final do comando entre 0% e 100%.

## Declaração de Uso de Inteligência Artificial

Ferramentas de inteligência artificial foram utilizadas como apoio pontual na elaboração deste trabalho, restringindo-se a duas finalidades específicas. A primeira consistiu no auxílio à busca de referências bibliográficas técnicas, etapa essencial para fundamentar fisicamente a escolha das tolerâncias do controlador e evitar a definição arbitrária desses valores. A segunda envolveu a transcrição e formatação de equações previamente deduzidas pelo grupo para a sintaxe LaTeX em Markdown, visando melhorar a clareza visual e a organização da documentação.

## Referências

- Duffie, J. A., & Beckman, W. A. (2013). *Solar Engineering of Thermal Processes* (4th ed.). Wiley.
- Fisher, C. J. (2010). *Using an Accelerometer for Inclination Sensing* (Application Note AN-1057). Analog Devices.

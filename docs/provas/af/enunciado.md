# Robótica Computacional 2026.2 - AF

Instruções para a avaliação:

* **Data e horário:** 30/11, das 10h às 14h.
* A prova tem duração de **4 horas**.
* Inicie a prova no Blackboard para que a ferramenta Smowl seja iniciada.
* O Smowl é obrigatório durante toda a prova.
* Só finalize o Blackboard depois de enviar a prova para o repositório informado, incluindo o hash do último commit na resposta do Blackboard.
* Durante a prova serão registrados a câmera, a tela, as páginas visitadas, os acessos on-line e o teclado.
* Coloque seu `nome` e `e-mail` no `README.md` do seu repositório.
* A prova deverá ser realizada individualmente.
* Não é permitido consultar a internet, com exceção do site da disciplina, do Blackboard e do repositório da avaliação informado no Blackboard.
* **Não é permitido usar ferramentas de IA**, como ChatGPT, Copilot, Gemini ou similares, durante a prova.
* Não é permitido usar ferramentas de automação com IA, como Codex, Claude Code ou similares.
* Não é permitido usar ferramentas colaborativas, como Google Docs, Google Slides, Notion ou similares.
* Não é permitido usar ferramentas de comunicação, como Discord, WhatsApp, Telegram ou similares.
* Não é permitido usar editores de código com IA, como Cursor ou Windsurf. É permitido apenas o uso do **VS Code**, com o Copilot desativado.
* Não é permitido acessar redes sociais, fóruns ou plataformas de comunicação.
* Não é permitido fazer `push` ou `pull` de repositórios que não sejam o repositório da avaliação informado no Blackboard.
* Faça commits e pushes regularmente durante a avaliação.
* Eventuais avisos importantes serão feitos em sala.
* A responsabilidade pelo funcionamento da infraestrutura, das configurações e do ambiente é de cada estudante.
* **SÓ SERÃO ACEITOS REPOSITÓRIOS DE ESTUDANTES QUE ASSINARAM A LISTA DE PRESENÇA.**

**BOA PROVA!**

## Atualização dos pacotes ROS 2

Execute os comandos abaixo para atualizar os pacotes obrigatórios para a prova:

```bash
cd ~/colcon_ws/src/my_simulation
git add .
git stash
git checkout main
git pull
cb
```

## Configuração do pacote ROS 2

* **Preparação inicial:** clone o repositório informado no Blackboard dentro da pasta `~/colcon_ws/src/` do SSD.
* **Criação do pacote:** dentro do diretório do seu repositório, crie um pacote chamado `avaliacao_af`.
* Para utilizar os módulos desenvolvidos no capítulo 3, inclua `robcomp_util` e `robcomp_interfaces` como dependências do pacote.

---

# Exercício 0 - Organização e qualidade (0,5)

Este exercício avalia a organização da entrega, a execução dos programas e a qualidade dos vídeos. Vale **0,5 ponto**, atribuído somente se todos os critérios abaixo forem atendidos.

## Critérios de avaliação

* O pacote `avaliacao_af` foi criado e configurado corretamente.
* As dependências do pacote estão declaradas corretamente.
* Todos os scripts da prova estão no módulo Python `avaliacao_af` do pacote `avaliacao_af`.
* Os nós ROS 2 são executados usando `ros2 run`.
* Os programas são executados sem alterações manuais durante a demonstração.
* Os vídeos permitem compreender claramente a execução e mostram os terminais solicitados.
* O `README.md` contém o nome completo, o e-mail e os links solicitados.

---

# Exercício 1 - Medidor de Vãos (2,5)

Baseando-se no código `base_control.py` do capítulo 3, crie um arquivo chamado `q1.py` com uma classe denominada `MedidorVaos`. A classe deve implementar um nó chamado `medidor_vaos_node`.

Nesta questão **não é permitido usar a câmera**. Utilize apenas o laser (`/scan`) e a odometria (`/odom`).

O robô começa parado, ao lado de uma **parede lateral** posicionada à sua **esquerda** e paralela a ele. A parede tem **3 vãos** (buracos) de larguras diferentes. No fim do percurso há uma **parede à frente** do robô.

O robô deve:

1. andar em linha reta, paralelo à parede lateral, usando o laser lateral para perceber quando está ao lado da parede e quando está ao lado de um vão;
2. medir, com a odometria, a **largura de cada vão** (distância percorrida entre o fim de um trecho de parede e o início do próximo);
3. parar ao detectar a parede à frente, a aproximadamente **0,5 m** dela;
4. imprimir no terminal a largura de cada vão e qual é o maior;
5. retornar à **pose inicial** (posição e orientação) e parar.

Exemplo de saída esperada:

```text
vao 1: 0.62 m
vao 2: 0.55 m
vao 3: 0.81 m
maior vao: vao 3 (0.81 m)
voltei ao inicio
```

A parede sempre tem 3 vãos, mas a posição e a largura de cada um podem mudar entre execuções do mundo. Não é permitido fixar no código as posições ou larguras dos vãos.

!!! dica
    Uma única leitura do laser é ruidosa. Use a média (ou o mínimo) de alguns feixes em torno da direção lateral para decidir se há parede ao lado do robô.

## Simulador

```bash
ros2 launch my_gazebo medidor_vaos.launch.py
```

## Requisitos

1. Deve existir um arquivo chamado `q1.py`.
2. A classe deve se chamar `MedidorVaos` e o nó, `medidor_vaos_node`.
3. A implementação deve seguir a estrutura de máquina de estados do exemplo `base_control.py`.
4. A função `control` deve ser a única a publicar no tópico `/cmd_vel` e deve permanecer idêntica à função fornecida no exemplo.
5. Não é permitido usar a **câmera**.
6. Não é permitido usar `sleep`, loops infinitos ou loops `while` para controlar o movimento dentro de estados.
7. Não é permitido fixar no código as posições ou larguras dos vãos.

## Rúbrica

1. **+0,5:** detecta o início e o fim de cada um dos 3 vãos e retorna à pose inicial.
2. **+1,0:** mede a largura de todos os vãos com erro máximo de **±20%** e indica o maior vão.
3. **+1,0:** mede a largura de todos os vãos com erro máximo de **±10%** e indica o maior vão.

Os itens são cumulativos: um item pressupõe o funcionamento dos anteriores.

## Vídeo

Grave um vídeo contínuo mostrando o terminal do nó, o terminal da simulação e o robô percorrendo toda a parede até a parede à frente, imprimindo as medidas e retornando ao início. Publique o vídeo no YouTube e inclua apenas o link no `README.md`.

---

# Exercício 2 - Derruba e Leva (4,0)

Baseando-se no código `base_control.py` do capítulo 3, crie um arquivo chamado `q2.py` com uma classe denominada `DerrubaLeva`. A classe deve implementar um nó chamado `derruba_leva_node`.

O robô começa no **centro** da arena. Ao redor dele existem **creepers** de três cores (vermelho, verde e azul) e, mais afastadas, **áreas no chão** de outras três cores (magenta, ciano e amarelo).

O robô conversa com uma **Central**. A Central publica no tópico `/comando`, usando mensagens do tipo `robcomp_interfaces.msg.CentralAFMSG`. O nó do aluno responde no tópico `/resposta`, usando mensagens do tipo `robcomp_interfaces.msg.RoboAFMSG`.

A Central envia as cores nos campos `cor_creeper` e `cor_area` e avisa o fim da prova com `fim = true`. O robô responde com um **código** no campo `estado`, usando as constantes definidas na própria mensagem, e com a cor correspondente, em texto, no campo `cor`:

| Constante | Código | Campo `cor` |
|---|---|---|
| `DERRUBEI` | 1 | cor do creeper derrubado |
| `CHEGUEI` | 2 | cor da área em que o robô parou |
| `VOLTEI` | 3 | vazio |
| `READY` | 4 | vazio |

Por exemplo, "derrubei o creeper verde" é `estado = 1` e `cor = "verde"`. 

Toda mensagem enviada pelo robô deve conter o **nome completo do aluno** no campo `aluno` e o **horário atual** no campo `timestamp` (do tipo `builtin_interfaces/Time`). O horário deve ser atualizado a cada publicação.

Para verificar as interfaces instaladas, utilize:

```bash
ros2 interface show robcomp_interfaces/msg/CentralAFMSG
ros2 interface show robcomp_interfaces/msg/RoboAFMSG
```

## Sequência

1. Ao iniciar, o robô publica `READY` uma única vez.
2. A Central envia `cor_creeper` (`vermelho`, `verde` ou `azul`) e `cor_area` (`magenta`, `ciano` ou `amarelo`), com `fim = false`.
3. O robô procura o creeper da cor `cor_creeper`, centraliza-o no campo de visão, avança e **derruba o creeper**. Então responde `DERRUBEI` com `cor = cor_creeper`.
4. O robô procura a **área no chão da cor `cor_area`**, vai até ela e para sobre ela. Então responde `CHEGUEI` com `cor = cor_area`.
5. O robô retorna ao centro e responde `VOLTEI`.
6. A Central repete os passos 2 a 5 com um **segundo par de cores**, com creeper e área diferentes dos da primeira rodada.
7. Por fim, a Central envia `fim = true` e o nó deve parar o robô e encerrar.

Exemplo de conversa:

```text
robo:    estado=READY     (4)
central: cor_creeper="verde"  cor_area="ciano"    fim=false
robo:    estado=DERRUBEI  (1)  cor="verde"
robo:    estado=CHEGUEI   (2)  cor="ciano"
robo:    estado=VOLTEI    (3)
central: cor_creeper="azul"   cor_area="amarelo"  fim=false
robo:    estado=DERRUBEI  (1)  cor="azul"
robo:    estado=CHEGUEI   (2)  cor="amarelo"
robo:    estado=VOLTEI    (3)
central: fim=true
```

!!! dica
    Um creeper já derrubado não deve ser escolhido novamente como alvo.

## Simulador

```bash
ros2 launch my_gazebo derruba_leva.launch.py
```

Para verificar a comunicação, mantenha dois outros terminais exibindo os tópicos:

```bash
ros2 topic echo /comando
```

```bash
ros2 topic echo /resposta
```

## Requisitos

1. Deve existir um arquivo chamado `q2.py`.
2. A classe deve se chamar `DerrubaLeva` e o nó, `derruba_leva_node`.
3. O nó deve assinar `/comando` com `robcomp_interfaces.msg.CentralAFMSG` e publicar em `/resposta` com `robcomp_interfaces.msg.RoboAFMSG`.
4. A implementação deve seguir a estrutura de máquina de estados do exemplo `base_control.py`.
5. A função `control` deve ser a única a publicar no tópico `/cmd_vel` e deve permanecer idêntica à função fornecida no exemplo.
6. Não é permitido usar `sleep`, loops infinitos ou loops `while` para controlar o movimento dentro de estados.
7. Cada mensagem da sequência deve ser publicada exatamente uma vez; não é permitido publicar continuamente ou enviar spam.
8. Não é permitido fixar no código as posições dos creepers ou das áreas, nem modificar o mundo manualmente.

## Rúbrica

1. **+0,5:** comunica-se com a Central usando os tipos customizados, preenchendo todos os campos apropriados e sem enviar spam.
2. **+1,0:** centraliza o creeper da cor correta e o derruba.
3. **+2,0:** vai até a área da cor indicada e para sobre ela (**+1,0** se apenas se aproximar e parar próximo à área, sem entrar na área do quadrado).
4. **+0,5:** retorna ao centro e completa as duas rodadas, encerrando ao receber `fim = true`.

Os itens são cumulativos: um item pressupõe o funcionamento dos anteriores.

## Vídeo

Grave um vídeo contínuo mostrando:

* o terminal do nó do robô;
* o terminal da simulação;
* o `echo` de `/comando` e `/resposta`;
* a janela com a visão do robô e os contornos detectados;
* as duas rodadas completas.

Publique o vídeo no YouTube e inclua apenas o link no `README.md`. Entregas parciais são aceitas, sem garantia de nota; explique no `README.md` e na descrição do vídeo até onde a implementação funciona.

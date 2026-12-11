# OpenSim-ExoGen

Gerador de modelos humano + exoesqueleto para OpenSim e MuJoCo, com foco nos parâmetros do exoesqueleto.

*Read in English: [README.md](README.md)*

## exo_builder — exoesqueleto configurável para modelos OpenSim e MuJoCo

Adiciona um exoesqueleto (atuação direta na junta) em volta de um modelo humano a
partir de um arquivo YAML (`.osim` do OpenSim, ou MJCF do MuJoCo com o mesmo humano
e o mesmo exo; ver [Backend MuJoCo](#backend-mujoco)), modela a interface humano–exo (cuffs, cinto,
amarração do pé, contato) e calcula as forças de interação.

## Estrutura

```
exo_builder/        pacote (config, layout, IR, CLI); ver "Arquitetura" abaixo
  opensim_backend/  adaptador, emissor, análise e ajuste de cinemática do exo para OpenSim
  mujoco_backend/   humano MuJoCo (esqueleto convertido), emissor MJCF, análise e ajuste
  presets/          exos prontos em YAML
  viewer/           visualizador web
examples/           moco_track_exo.py (MocoTrack com exo)
tests/              pytest
models/             subject_walk_contact.osim (modelo humano base) + Geometry/ (malhas .vtp)
  mujoco/           o mesmo humano convertido para MuJoCo (.skeleton.json + .xml só do humano)
data/walking/       marcha: MARKERS (.trc), MOCAP-IK (.mot), FORCE-MOT, SETUP-ID, SO-results
legacy/             scripts, modelos, setups e resultados do fluxo antigo (ver legacy/README.md)
```

### Arquitetura

O gerador é dividido para que cada simulador só precise do seu próprio adaptador,
emissor e análise (hoje OpenSim e MuJoCo):

```
modelo humano --adaptador humano do backend--> HumanSnapshot --landmarks.py--> Landmarks
config + Landmarks --layout.py + interaction.py--> ExoIR (ir.py)
ExoIR --emissor do backend--> modelo do simulador (opensim_backend/emitter.py -> .osim,
                                                  mujoco_backend/emitter.py -> MJCF)
```

`ir.py`, `landmarks.py`, `layout.py`, `interaction.py`, `config.py`, `geometry.py`
e `analysis.py` (formato comum das cargas, resumos, gráficos) não importam o OpenSim
(`tests/test_ir.py` verifica isso). A IR é uma lista de corpos, frames, formas,
juntas, forças em coordenadas, bushings, welds e contatos no frame ground e nos
frames dos corpos do modelo humano, em unidades SI. `opensim_backend/` concentra
tudo o que fala com o OpenSim; os caminhos antigos (`exo_builder.analysis`,
`exo_builder.kinematics`, `exo_builder.human`, ...) continuam funcionando. O
visualizador usa uma interface `Session` (`viewer/session.py`, com o contrato JSON
da página); `viewer/opensim_session.py` e `viewer/mujoco_session.py` a implementam e
`--backend` escolhe uma ao iniciar. `import exo_builder` funciona sem o OpenSim (aí
só o backend MuJoCo fica disponível).

## Instalação

### Requisitos

| Pacote | Usado em | Testado com |
|---|---|---|
| Python | tudo | 3.11 (Windows, conda) e 3.13 (Linux) |
| Bindings Python do [OpenSim](https://opensim.stanford.edu/) (`opensim`, inclui o Moco) | backend OpenSim e seu visualizador, Moco, `convert-human`, exportar `.osim`, os testes | 4.6; os testes de contrato da API também passam na 4.5 |
| numpy | tudo | 2.5.3 |
| scipy | `fit` (cinemática do exo, `scipy.optimize`) | 1.18.1 |
| PyYAML | ler/gravar configs do exo | 6.0.3 |
| matplotlib | só `forces --plot` | 3.11.2 |
| pytest | rodar os testes | 9.2.0 |
| [MuJoCo](https://mujoco.org/) (`mujoco`, opcional) | o backend MuJoCo e seu visualizador, exportar `.xml` (`pip install -e ".[mujoco]"`) | 4.1.0; também verificado na 3.7.0 (mínima) |

**De qual simulador você precisa?** Qualquer um dos dois basta para montar exos e
vê-los no visualizador:

| Você instala | Pode usar |
|---|---|
| OpenSim | tudo menos o backend MuJoCo: modelos `.osim`, `fit`, `forces`, visualizador, Moco, testes |
| OpenSim + MuJoCo (recomendado) | tudo, inclusive exportar MJCF pelo visualizador OpenSim e converter seu próprio modelo humano para o MuJoCo |
| Só MuJoCo | o backend MuJoCo no humano que vem no repositório (já convertido): `build --backend mujoco`, `forces MODELO.xml`, `viewer --backend mujoco`, exportar `.xml`. Não: modelos `.osim`, `fit`, Moco, `convert-human`, os testes (eles comparam com o OpenSim) |

As versões "testado com" são as da última rodada completa dos testes (135 testes, Linux,
Python 3.13, wheel `opensim` 4.6 do PyPI, `mujoco` 4.1.0). No Windows o projeto é desenvolvido num
ambiente conda com OpenSim 4.6 e Python 3.11. O pacote declara `requires-python >= 3.9`
e nenhum limite superior; a versão de referência é o OpenSim 4.6.

O visualizador não precisa de pacote Python extra (usa o servidor HTTP da biblioteca
padrão). A página carrega o [three.js](https://threejs.org/) 0.160.0 da CDN jsdelivr,
então o navegador precisa de internet.

### Ambiente recomendado: conda

Os bindings Python do OpenSim são distribuídos no canal conda `opensim-org`. É o
ambiente em que o projeto é desenvolvido:

```bash
conda create -n opensim46 python=3.11
conda activate opensim46
conda install -c opensim-org opensim=4.6

git clone https://github.com/adrianoarouck/OpenSim-ExoGen.git
cd OpenSim-ExoGen
pip install -e ".[test]"                        # exo_builder + scipy, pyyaml, matplotlib, pytest
```

`pip install -e .` instala o pacote em modo editável e cria o comando `exo-builder`
(igual a `python -m exo_builder`). Instalar é opcional: todos os comandos abaixo também
funcionam a partir da raiz do projeto sem isso, desde que as dependências existam.

Para adicionar o MuJoCo ao mesmo ambiente (opcional, ver a tabela acima; o `mujoco`
vem do PyPI, também dentro do conda):

```bash
pip install -e ".[test,mujoco]"
```

Conferindo a instalação:

```bash
python -c "import exo_builder, opensim; print(opensim.GetVersionAndDate())"
python -c "import exo_builder, mujoco; print(mujoco.__version__)"     # se adicionou o MuJoCo
python -m pytest            # ~1-2 min; os testes MuJoCo são pulados sem o mujoco
```

No Windows, se houver outra instalação do OpenSim no `PATH` do sistema ou o Moco não
encontrar o Ipopt, veja [Problemas de ambiente](#problemas-de-ambiente).

### Alternativa: só pip (Linux)

Existe também um wheel `opensim` 4.6 no PyPI. É o que as rodadas automáticas de teste
usam, em Linux x86_64 (Moco incluído):

```bash
python -m venv .venv && source .venv/bin/activate
pip install opensim==4.6
pip install -e ".[test,mujoco]"                 # tire o ",mujoco" se não precisar do MuJoCo
```

### Alternativa: só MuJoCo (qualquer sistema)

O MuJoCo tem wheels no PyPI para Windows, macOS e Linux, então isto funciona sem conda:

```bash
python -m venv .venv
source .venv/bin/activate                      # Windows: .venv\Scripts\activate
git clone https://github.com/adrianoarouck/OpenSim-ExoGen.git
cd OpenSim-ExoGen
pip install -e ".[mujoco]"
python -m exo_builder build full_bilateral --backend mujoco -o subject_full_exo.xml
```

O que funciona assim está na tabela acima. Um comando que precisa do OpenSim para com
uma mensagem dizendo isso (e o que usar no lugar).

### Regra de ouro

> A primeira importação de qualquer script deve ser `import exo_builder`.
> No Windows com OpenSim 4.6 ele resolve três conflitos de DLL que derrubam o
> processo ou o Moco (ver [Problemas de ambiente](#problemas-de-ambiente)).

## Uso

Rode os comandos abaixo a partir da raiz do projeto (os caminhos padrão apontam para
`models/` e `data/`). `python -m exo_builder` e `exo-builder` são o mesmo comando. O
fluxo do OpenSim vem primeiro; o do MuJoCo está em
[Começo rápido com MuJoCo](#começo-rápido-com-mujoco).

### Linha de comando

```bash
python -m exo_builder presets                                    # lista os presets
python -m exo_builder build hip_bilateral --model models/subject_walk_contact.osim -o subject_hip_exo.osim
python -m exo_builder fit subject_hip_exo.osim data/walking/MOCAP-IK/walking1.mot -o walking1_exo.mot
python -m exo_builder forces subject_hip_exo.osim walking1_exo.mot -o walking1_cuffs.sto --plot cuffs.png
```

| Comando | O que faz | Opções |
|---|---|---|
| `presets` | lista os presets de `exo_builder/presets/` | |
| `build CONFIG --model HUMANO.osim -o SAIDA.osim` | adiciona o exo descrito em `CONFIG` (nome de preset ou caminho de YAML) ao modelo humano | `--name` nome do modelo, `--info ARQ.json` info do build (acoplamentos, avisos) |
| `fit MODELO.osim MOVIMENTO.mot -o SAIDA.mot` | coordenadas do exo para um movimento humano (resultado de IK), ver [Cinemática do exo](#cinemática-do-exo-a-partir-do-humano) | `--step N` usa um quadro a cada N |
| `forces MODELO.osim MOVIMENTO.mot -o SAIDA.sto` | cargas nos cuffs/cinto/amarração ao longo de um movimento com coordenadas do humano **e** do exo (ex.: saída do `fit`) | `--plot ARQ.png`, `--no-speeds` ignora o amortecimento |
| `build CONFIG --backend mujoco -o SAIDA.xml` | o mesmo exo no humano MuJoCo, em MJCF | `--model ESQUELETO.json` (padrão: o modelo convertido que vem no repositório), `--name`, `--info` |
| `forces MODELO.xml MOVIMENTO.mot -o SAIDA.sto` | MuJoCo: ajusta o exo a cada quadro de um movimento **do humano** e calcula as cargas, com amortecimento por velocidades de diferenças finitas, como o do OpenSim | `--no-speeds` (só elástico), `--step N` (velocidades sobre os quadros usados: 1 é o mais próximo do OpenSim), `--plot` |
| `convert-human HUMANO.osim -o SAIDA.skeleton.json` | conversão única de um `.osim` humano para o backend MuJoCo (precisa do OpenSim; também grava um `.xml` só do humano) | |

Fluxo típico: copie um preset (ou
[full_bilateral.yaml](exo_builder/presets/full_bilateral.yaml), o template comentado),
edite (ver [Descrevendo um exo](#descrevendo-um-exo-yaml)) ou ajuste no visualizador,
depois `build` → `fit` → `forces`, ou use o `.osim` no OpenSim (ID/SO/Moco).

### Python

```python
import exo_builder                       # primeiro!
import opensim as osim
model, info = exo_builder.build_exo("models/subject_walk_contact.osim", "my_exo.yaml")
model.printToXML("human_with_exo.osim")
print(info["couplings"], info["warnings"])
```

`build_exo` recebe o modelo humano (caminho ou `osim.Model`) e um nome de preset, um
caminho de YAML ou um dict. As outras peças são
`exo_builder.kinematics.fit_exo_to_motion` e
`exo_builder.analysis.coupling_loads` / `coupling_loads_over_motion`. O equivalente
no MuJoCo (`exo_builder.build_mjcf`) está em [Backend MuJoCo](#backend-mujoco).

### Começo rápido com MuJoCo

```bash
# 1. o exo no humano MuJoCo, em MJCF (+ a config resolvida, subject_full_exo.exo.yaml)
python -m exo_builder build full_bilateral --backend mujoco -o subject_full_exo.xml
# 2. ver no visualizador do próprio MuJoCo (no macOS: mjpython -m mujoco.viewer ...)
python -m mujoco.viewer --mjcf=subject_full_exo.xml
# 3. cargas nos acoplamentos ao longo de um movimento humano (o exo é ajustado a cada quadro)
python -m exo_builder forces subject_full_exo.xml data/walking/MOCAP-IK/walking1.mot -o walking1_cuffs.sto --plot cuffs.png
# 4. ou editar o exo de forma interativa, calculado pelo MuJoCo, e exportar .xml pela página
python -m exo_builder.viewer --backend mujoco --config full_bilateral
```

O que o `.xml` contém, para usar no seu próprio código MuJoCo:

* **Unidades e eixos**: SI, Z para cima (o OpenSim é Y para cima). Corpos, juntas e
  coordenadas mantêm os nomes e valores do OpenSim, então
  `data.joint("knee_angle_r").qpos` é o ângulo do joelho do OpenSim; cada junta do
  OpenSim é um site com o mesmo nome.
* **Keyframe `default`**: a pose padrão do humano (em pé) com o exo ajustado e todos os
  acoplamentos com carga zero. Comece dele (`mujoco.mj_resetDataKeyframe(model, data, 0)`).
  Como no `.osim`, essa pose tem `pelvis_ty` = 0,93 m, o que põe os pés 9 cm dentro do
  chão: antes de simular com contato do pé, suba o `pelvis_ty` para cerca de 1,023 m
  (pés no chão, o valor que o visualizador usa).
* **Atuadores**: um motor por grau de liberdade atuado do exo, `tau_exo_<gdl>_<lado>`,
  com `ctrlrange` [-1, 1] e `gear` = o `max_torque` do grau de liberdade (controle 1 =
  torque máximo); o humano só tem os atuadores residuais da pelve do `.osim`
  (`tau_pelvis_*`). Sem músculos: numa simulação livre o humano, sem controlador,
  desaba, como um modelo OpenSim sem atuação. O visualizador do MuJoCo já começa
  simulando: pause (espaço) e carregue o keyframe para ver o modelo parado.
* **Acoplamentos**: cada cuff, cinto ou amarração é um corpo `<acoplamento>_bushing`
  (ex.: `thigh_cuff_r_bushing`) cujas 6 juntas são a deflexão do bushing; a força
  passiva delas é a carga no cuff. `exo_builder.mujoco_backend.analysis.coupling_loads`
  transforma isso na mesma tabela do OpenSim (AP / axial / ML, no frame do cuff).
* **Aparência**: o MJCF desenha os ossos como cápsulas simples (as malhas `.vtp` não
  estão nele; o visualizador web mostra). As peças do exo são só visuais (sem colisão).

Seu próprio modelo humano: converta o `.osim` uma vez, numa máquina com OpenSim, e
passe o esqueleto para o `build` / visualizador (o modelo do repositório já vem
convertido):

```bash
python -m exo_builder convert-human meu_sujeito.osim -o models/mujoco/meu_sujeito.skeleton.json
python -m exo_builder build full_bilateral --backend mujoco --model models/mujoco/meu_sujeito.skeleton.json -o meu_sujeito_exo.xml
python -m exo_builder.viewer --backend mujoco --model models/mujoco/meu_sujeito.skeleton.json
```

### Visualizador

```bash
python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral
python -m exo_builder.viewer --backend mujoco --config full_bilateral   # mesma página, modelo MuJoCo
```

Abre `http://127.0.0.1:8765/` no navegador. Opções: `--backend opensim|mujoco`
(escolhido ao iniciar; para trocar, reinicie o visualizador), `--model`, `--port`,
`--no-browser`. Ver [Visualizador](#visualizador-1).

### Exemplo Moco

```bash
python examples/moco_track_exo.py --preset hip_bilateral --t0 0.5 --t1 0.8
```

Opções: `--preset` (nome ou YAML), `--model`, `--motion` (`.mot` de IK do humano,
padrão `data/walking/MOCAP-IK/walking1.mot`), `--t0/--t1` (janela de tempo, s),
`--mesh` (intervalo da malha, s, padrão 0.05), `--max-iter` (Ipopt, padrão 500),
`--out` (padrão `results/moco_exo`). Ver [Moco](#moco).

## Descrevendo um exo (YAML)

Todo arquivo é mesclado sobre os padrões de `exo_builder/config.py::DEFAULTS`, então
basta escrever o que muda. O template comentado completo é
[exo_builder/presets/full_bilateral.yaml](exo_builder/presets/full_bilateral.yaml).
Ângulos em graus, SI no resto, `{s}` vira `r`/`l`.

| Preset | O que é |
|---|---|
| `full_bilateral` | cinto + quadril (flexão atuada, adução/rotação passivas) + joelho + tornozelo, dois lados |
| `full_plate_contact` | igual, mas a placa do pé carrega o contato com o chão |
| `hip_bilateral` | cinto + coxas, só flexão de quadril atuada |
| `hip_knee_left` | unilateral esquerdo, quadril + joelho |
| `knee_right` | joelho direito sem cinto (coxa “flutuante” presa só pelos cuffs) |
| `ankle_bilateral` | canela + placa do pé, sem cinto |

Exemplos de edição:

```yaml
name: meu_exo
sides: [r]                                  # unilateral
segments:
  foot: {enabled: false}                    # remove o pé (e a junta do tornozelo)
  thigh:
    mass: 1.2
    cuffs:                                  # quantos cuffs quiser
      - {name: thigh_prox, along_segment: 0.3, width: 0.06}     # 0 = quadril, 1 = joelho; largura em m
      - name: thigh_dist
        along_segment: 0.8
        model: nonlinear
        stiffness_cubic: {anteroposterior: 2.0e+6}               # N/m³
joints:
  knee:
    misalignment: [0.0, 0.02, 0.0]          # eixo do exo 2 cm acima do joelho anatômico
    dofs:
      flexion: {max_torque: 60, limits: soft}
overrides:
  l: {segments: {thigh: {mass: 1.4}}}       # parâmetro diferente só no lado esquerdo
```

Regras da cadeia: `pelvis → thigh → shank → foot`. Juntas existem entre segmentos
habilitados consecutivos (quadril, joelho, tornozelo). Um segmento cujo pai está
desabilitado vira **raiz flutuante** (junta 6-DOF ao ground), presa ao humano só
pelos cuffs. DOFs: `enabled` (senão é travado), `actuated` (cria `tau_exo_*`, um
`CoordinateActuator` com `optimal_force = max_torque`), `passive_stiffness/passive_damping`
(mola/amortecedor torsional na junta), `limits: clamp | soft | none`. O eixo padrão (`axis: human`) é o da
coordenada humana correspondente, então ângulo positivo do exo = do humano.

### Tamanho do humano

`human.size` escala o modelo humano antes de o exo ser ajustado a ele, então barras,
raios dos cuffs e centros das juntas acompanham:

```yaml
human:
  size: {height: 1.87, hip_width: 0.387, mass: 110.7}   # vazio / null = como o modelo é
```

Cada corpo é escalado no eixo Y (ao longo do segmento) por altura / altura do modelo
e em X e Z (circunferência) por hip_width / largura do quadril do modelo; o
comprimento do pé segue a altura. As massas dos segmentos mantêm a distribuição e
somam `mass`. A estatura do próprio modelo é estimada pela altura do quadril
(quadril = 0,530 × estatura, Drillis & Contini via Winter); a largura do quadril é a
distância entre os centros do quadril mais os dois raios da coxa. O visualizador tem
botões 5% / 50% / 95%: homens do levantamento ANSUR II do Exército dos EUA (2012),
estatura 1,648 / 1,755 / 1,870 m, largura do quadril 0,308 / 0,344 / 0,387 m, massa
64,4 / 84,6 / 110,7 kg. Cada valor é o percentil daquela medida isolada, então juntos
descrevem alguém baixo e magro, alguém mediano e alguém alto e pesado, não pessoas
exatas.

## Interface humano–exo

Cada acoplamento é um par de frames coincidentes na pose default (pré-carga zero),
um no humano (`<nome>_human`) e outro no exo (`<nome>_exo`), ligados por:

* `linear` → `BushingForce` 6-DOF; `nonlinear` → `ExpressionBasedBushingForce`
  (`F = k·d + cubic·d³`, ou expressões próprias em `delta_x..z`/`theta_x..z`);
* `weld` → `WeldConstraint` (cinto ou pé rígidos).

Direções do frame do cuff (iguais para cuffs, `attach` do cinto e `binding` do pé):

| Chave | Eixo | Sentido positivo |
|---|---|---|
| `anteroposterior` | X | para a frente |
| `longitudinal` | Y | ao longo do segmento, em direção à junta proximal (para cima) |
| `mediolateral` | Z | para a direita do corpo |

Parâmetros de cada acoplamento (por direção):

| Chave | Unidade | O que é |
|---|---|---|
| `stiffness_translational` | N/m | rigidez para o exo se deslocar em relação ao membro |
| `stiffness_rotational` | N·m/rad | rigidez para o exo girar em relação ao membro (em torno de cada eixo) |
| `damping_translational` | N·s/m | amortecimento da velocidade relativa |
| `damping_rotational` | N·m·s/rad | amortecimento da velocidade angular relativa |
| `stiffness_cubic` | N/m³ | só `nonlinear`: F = k·d + k3·d³ |

Cuff: `along_segment` (0–1: 0 = junta proximal, 1 = distal), `width` (m), `radius`
(m ou `auto`), `offset` (m, nas três direções). Todas as chaves com unidade e
descrição estão em `PARAM_DOCS` (`exo_builder/config.py`), que também gera os “?”
do visualizador. Arquivos com os nomes antigos (`at`, `ap/axial/ml`,
`translational`, `cubic`, `stiffness/damping` das juntas) são convertidos
automaticamente ao carregar.

Valores padrão anteroposteriores: coxa k = 3283 N/m, b = 367 N·s/m; canela k = 5645 N/m,
b = 418 N·s/m ([doi:10.1007/s11071-022-07876-8](https://doi.org/10.1007/s11071-022-07876-8)).
Os demais (longitudinal, mediolateral, rotacionais, cinto, amarração do pé) são
estimativas de engenharia — ajuste-os.

Pé (`segments.foot.mode`): `weld` (legado), `bushing` (amarração; só o humano toca
o chão) ou `plate_contact` (as esferas de contato do humano passam a empurrar um
half-space no topo da placa, e a placa ganha esferas próprias contra o chão, com
os mesmos parâmetros).

### Modelos de cuff

`model` escolhe como cada cuff é modelado (em `cuff_defaults` ou em cada cuff). As
chaves de rigidez/amortecimento do tecido acima valem para `linear`, `nonlinear`,
`ring` e `sliding`; cada modelo tem um bloco próprio para o resto. Cada opção do
menu `model` do visualizador mostra a mesma explicação e as referências.

| `model` | O que é | Elementos do OpenSim | Fontes |
|---|---|---|---|
| `linear` (padrão) | Kelvin-Voigt: mola ∥ amortecedor 6-DOF entre um ponto do membro e um do exo; cinta, pele e músculo juntos | `BushingForce` | [1] calibrado no OpenSim, [2] k/b sagitais padrão, [3] melhor compromisso entre 32 modelos, [4] rigidez 6×6 medida |
| `nonlinear` | linear + termo cúbico por direção (`F = k·d + k3·d³`) ou expressões próprias | `ExpressionBasedBushingForce` | [3] termos de mola até 3ª ordem |
| `ring` | dois corpos em série: um anel (com a massa do cuff) preso ao exo por uma mola-amortecedor rígida da **cinta** e à perna pela mola-amortecedor do **tecido**; com amortecimento se comporta como um sólido linear padrão (relaxação) | corpo `exo_<cuff>_ring` numa junta 6-DOF a partir do membro, buchas `<cuff>` (tecido) + `<cuff>_strap` | [5] cintas como corpos rígidos com ligações macias, [2] molas de cinta + tecido |
| `sliding` | o anel desliza ao longo do eixo do membro e gira em torno dele contra atrito de Coulomb suave (µ·N·tanh(v/v_t)); a mola-amortecedor do tecido liga o anel a um **ponto fixo do exo**, então o ponto da força fica no exo e anda ao longo da perna | anel numa `CustomJoint` (`<cuff>_slide`, `<cuff>_twist`), atrito com `ExpressionBasedCoordinateForce`, bucha `<cuff>` | [6] atrito de Coulomb na interface (µ = 0,5), [7] escorregamento de ~10 mm medido |
| `contact` | unilateral: fileiras de pads (esferas no exo) pressionam planos tangentes à pele com contato de Hertz só de compressão, amortecimento de Hunt-Crossley e atrito. O cuff só empurra, então a cinta age puxando a concha contra o membro; `preload_force` é o aperto da cinta; os pads descolam, deslizam e inclinam sozinhos; o lado da concha (`shell_arc`, centrado na haste) e o lado da cinta têm rigidez própria | `SmoothSphereHalfSpaceForce` `<cuff>_pad<fileira>_<k>` | [5] nós de contato com força normal + Coulomb, [8] cintas discretizadas com contato não linear, atrito e tensão, [6] força normal unilateral, [9] Hunt-Crossley |

Observações:

* A combinação em série do `ring` e a junta de deslizamento/giro do `sliding` são
  composições dos elementos acima, não um modelo calibrado como um todo em um
  artigo. Os valores padrão da cinta, do atrito e dos pads são estimativas de
  engenharia; os pads foram ajustados para que, em movimentos pequenos, um cuff
  `contact` seja quase tão rígido quanto o cuff `linear` padrão da coxa (~3,3 kN/m
  anteroposterior).
* O `sliding` usa atrito suave: com uma carga axial constante abaixo de µ·N o cuff
  ainda escorrega devagar (não há aderência perfeita). `transition_velocity` menor
  escorrega menos, mas integra mais devagar.
* Custo: `ring` e `sliding` acrescentam 6 e 2 coordenadas por cuff, e um anel leve
  entre molas rígidas é um modo rápido (passos de integração menores). `contact`
  acrescenta `rows × pads_around` forças de contato por cuff (16 por padrão). Nos
  testes, 1 s de simulação direta do `knee_right` leva ~1,5 s com `linear`, ~17 s
  com `ring` e ~8 s com `contact`.
* O `contact` não tem rigidez axial nem de torção, só atrito, então o membro pode
  deslizar dentro do cuff e as cargas diferem do `linear` (ex.: `full_bilateral`,
  quadril 30°, joelho 60°: cuff da canela ~77 N em vez de ~115 N).
* `weld` não é aceito em cuffs (um cuff rígido trava o membro no exo); o cinto e a
  amarração do pé oferecem `linear`, `nonlinear` e `weld`.

As referências [1]–[9] estão listadas no [README em inglês](README.md#cuff-models).

### Forças de interação

Como a força surge (modelo `linear`; os outros estão em
[Modelos de cuff](#modelos-de-cuff)): cada acoplamento liga um ponto do membro a um ponto do exo, que
coincidem na pose de referência. Quando o exo se desloca ou gira em relação ao membro,
a mola-amortecedor gera **F = −K·deslocamento − B·velocidade** (e um momento
**M = −Kr·θ − Br·ω**), expressos nas direções do cuff. Ela age no centro do cuff: no
humano num sentido e no exo no sentido oposto (ação e reação).

`analysis.coupling_loads(model, state)` e `coupling_loads_over_motion(model, mot)`
devolvem, para cada acoplamento, o que o exo aplica **no humano**, no frame do cuff:
`F_ap` (anteroposterior), `F_axial` (longitudinal), `F_ml` (mediolateral), `M_ap`,
`M_axial` (torção em torno do membro), `M_ml`, `F_lat` (+ lateral do lado),
`F_radial` (√(F_ap²+F_ml²), perpendicular ao membro) e `F_total`, em N e N·m. No
`ring` é a bucha do tecido; no `sliding`, a bucha do tecido no frame do anel (que
desliza e gira); no `contact`, a soma das forças dos pads em torno do centro do cuff.

### Cinemática do exo a partir do humano

`kinematics.fit_exo_to_motion` resolve, quadro a quadro, as coordenadas do exo que
minimizam a energia elástica dos acoplamentos com o humano fixo (pose de um exo
sem massa e sem atuação). Gera um `.mot` completo (humano + exo) para ID/SO, guess
do Moco ou análise de forças. Substitui o `legacy/scripts/IK_setup_virtual_marker.py`.
Atrito não é energia, então o ajuste supõe que os cuffs não escorregam: cuffs
`sliding` mantêm os valores de deslizamento/giro, e os pads do `contact` ganham só
um termo tangencial fraco que os impede de derivar (a energia normal segue a lei de
força do OpenSim; os termos cúbicos do `nonlinear` também entram na energia).

## Moco

[examples/moco_track_exo.py](examples/moco_track_exo.py): constrói o exo, ajusta a
cinemática, roda `MocoTrack` (sem músculos, reservas só nas coordenadas humanas) e
calcula as forças nos cuffs ao longo da solução. Testado: `hip_bilateral`,
0,5–0,8 s, malha 0,05 s → *Optimal Solution Found* em ~60 s. Com cuffs `ring`,
`sliding` ou `contact` o mesmo problema ainda não converge (atinge 500 iterações do Ipopt).

Observação sobre o `legacy/scripts/exampleMocoTrack.py`: a remoção de atuadores do exo usa
`remove(qt)` com índice fixo (remove o item errado) e depois `track.setModel(modelProcessor)`
usa o processor original, descartando o modelo modificado.

## Visualizador

`python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral`
abre `http://127.0.0.1:8765/`: 3D à esquerda; à direita, abas **Exo** (formulário
gerado da config: qualquer chave nova do YAML aparece sozinha; reconstrói ao editar),
**Pose** (sliders das coordenadas humanas, exo ajustado automaticamente),
**Movimento** (carrega um `.mot`, ajusta e anima, com gráfico por acoplamento) e
**Forças** (tabela). Poses prontas na aba Pose: em pé, sentado, agachamento, meio
agachamento e subindo degrau; com “pés no chão” a altura da pelve é ajustada para o
contato mais baixo do pé tocar o chão. Cada campo mostra a unidade e um “?” com a
explicação. Uma caixa “Human size” no topo define estatura, largura do quadril e
massa (com presets 5% / 50% / 95%), e cada acoplamento só mostra os parâmetros do
modelo selecionado (ex.: `stiffness_cubic` com `nonlinear`, `ring`, `sliding`; os
pads com `contact`). As setas de força têm a ponta no centro do cuff (onde a força age),
aparecem por cima da malha, com o valor em N; dá para ver a resultante ou as
componentes nos eixos do cuff, e alternar entre a força no humano e a reação no exo.
Salva YAML e exporta o modelo (ao lado, a config resolvida como `.exo.yaml`).
Three.js vem do jsdelivr (precisa de internet no navegador). O botão **Theme** alterna
entre auto (segue o sistema), claro e escuro; a escolha fica salva no navegador.

**Simulador (`--backend`).** O visualizador constrói, posiciona e analisa o modelo com
um simulador, escolhido ao iniciar; para trocar, pare e inicie de novo com o outro
`--backend`. A página é a mesma nos dois.

* `opensim` (padrão): constrói numa cópia sem músculos do `.osim` de `--model`.
* `mujoco`: constrói o MJCF no humano convertido (`--model` pode ser um JSON de
  esqueleto, um `.osim` com cópia convertida em `<pasta dele>/mujoco/`, ou qualquer
  `.osim` se o OpenSim estiver instalado para convertê-lo; padrão: o modelo do
  repositório). Precisa do `mujoco`, não do OpenSim. Poses, autofit, pés no chão,
  forças e movimentos dão os mesmos números do OpenSim (poses prontas dentro de
  0,05 N; nos movimentos as cargas convergem para as do OpenSim conforme o passo
  diminui, pois os dois usam velocidades por diferenças finitas para o
  amortecimento). A aba Exo só oferece o que o backend MuJoCo modela (sem cuffs
  `sliding` / `contact`, sem pé `plate_contact`); um preset que os use é avisado e
  não é construído.

**Exportar.** Um menu de formato ao lado de Export: OpenSim `.osim` (construído no
modelo original, com músculos; precisa do OpenSim) ou MuJoCo `.xml` (MJCF; precisa do
`mujoco`, e também do OpenSim quando o visualizador roda no OpenSim, para converter o
humano). Os dois backends escrevem o mesmo arquivo para a mesma config. A seção
`mujoco` da aba Exo tem as configurações do MuJoCo (`timestep`, `integrator`,
`bushing_body_mass`, `bushing_armature`, `weld_solref`, `weld_solimp`,
`foot_contact_solref`, `foot_contact_solimp`, ver [Backend MuJoCo](#backend-mujoco));
ela aparece quando dá para exportar MJCF.

## Backend MuJoCo

As mesmas configs montam o mesmo exo no mesmo humano no MuJoCo (MJCF, Z para cima).
O programa gera o modelo e o confere contra o OpenSim; simular fica com você
(carregue o `.xml` no seu código MuJoCo e comece do keyframe `default`). Comandos e o
que o `.xml` contém: [Começo rápido com MuJoCo](#começo-rápido-com-mujoco). Em Python:

```python
import exo_builder
import mujoco
from exo_builder.mujoco_backend import analysis
b = exo_builder.build_mjcf(None, "full_bilateral")   # None = humano convertido do repositório
b.save("subject_full_exo.xml")                       # b.model: MjModel compilado, b.info como no OpenSim
data = mujoco.MjData(b.model)
analysis.set_pose(b.model, data, {"hip_flexion_r": 1.0, "knee_angle_r": 1.2})  # nomes do OpenSim, rad / m
analysis.ExoFitter(b.model).fit(data)                # o mesmo ajuste por energia do OpenSim
loads = analysis.coupling_loads(b.model, data)       # mesmas chaves/frames da análise do OpenSim
```

**Humano.** `convert-human` lê o `.osim` uma vez (o OpenSim só é preciso nesse passo)
e grava `models/mujoco/subject_walk_contact.skeleton.json`: corpos (massa, centro de
massa, inércia), juntas, coordenadas, esferas de contato, chão, marcadores,
atuadores de coordenada e as malhas visuais (arquivos `.vtp` e seus frames, desenhados
pelo visualizador; o MJCF em si mostra cápsulas simples nos ossos). Os músculos ficam de fora (ver abaixo). O `human.size` é
aplicado no MuJoCo com as regras do `Model.scale` do OpenSim (mesmos fatores, escala
de inércia e distribuição de massa), então o humano escalado no MuJoCo bate com o
escalado no OpenSim. Os corpos mantêm nomes e frames do OpenSim; cada junta do
OpenSim vira um site com o mesmo nome (o `human.joints` da config se refere a eles);
as coordenadas mantêm nomes e unidades, então o `qpos` de `knee_angle_r` é o valor
do OpenSim. Funções de uma coordenada (walker knee, patela) viram juntas ligadas a
ela por uma equality de junta quártica (erro do ajuste < 1e-5 no joelho; ~1,5° na
orientação da patela, que não carrega exo).

**Exo.** Mapeamento dos elementos:

| IR | MJCF |
|---|---|
| corpo, frame, forma do exo | body (inércia explícita), site, geom visual (sem colisão) |
| junta custom / raiz 6-DOF | slides nos eixos do frame pai, depois hinges na ordem dos eixos (= `CustomJoint` do OpenSim) |
| atuador | motor, `gear` = torque máximo, `ctrlrange` [-1, 1] |
| mola/amortecedor passivo | stiffness / springref / damping da junta |
| limite suave | tendão fixo com mola de zona morta fora do range (sem a suavização de 2° e sem o amortecimento fora do range) |
| bushing (cuff, cinto, amarração) | **corpo de ligação** no frame do humano com 3 slides + 3 hinges (X-Y-Z), cada um com a rigidez do bushing (termo cúbico pelo polinômio de rigidez da junta) e o amortecimento, soldado ao frame do exo. Os valores das juntas são exatamente a deflexão do bushing do OpenSim, então as forças são as mesmas |
| cuff ring | as 6 juntas do próprio anel são o bushing do tecido; a cinta é um corpo de ligação |
| weld | equality weld entre sites |

Fora da v1 (recusados com mensagem clara): cuffs `sliding` e `contact`, pé
`plate_contact`, `expressions` customizadas no bushing. Para esses, use o OpenSim.

**Parâmetros só do MuJoCo** (`mujoco:` na config, ignorados pelo OpenSim; ver os
tooltips em `config.PARAM_DOCS`): `timestep` (0,5 ms), `integrator`
(`implicitfast`), `bushing_body_mass` (0,1 kg: o corpo de ligação é uma fatia da
peça do exo a que é soldado, então massa, centro de massa e inércia do exo não
mudam), `bushing_armature` (1e-4 kg·m² nos hinges de ligação, mantém estáveis as
cintas rígidas com amortecimento), `weld_solref` / `weld_solimp` (welds quase
rígidos: erros de micrômetros), `foot_contact_solref` / `foot_contact_solimp`
(contatos do pé, abaixo).

**Contatos.** No MuJoCo o contato nasce da geometria: cada par de geoms que pode
colidir (`contype` / `conaffinity`) gera uma restrição macia cuja força segue
`solref` / `solimp` (constante de tempo, razão de amortecimento, impedância), com um
único coeficiente de atrito. No MJCF só as esferas de contato do pé do humano
(calcanhar, metatarsos, hálux: as mesmas esferas, raios e posições do OpenSim)
colidem, e só com o plano do chão; esferas entre si, cápsulas dos ossos e todas as
peças do exo são só visuais, então o exo não encosta no humano nem no chão (fica
preso apenas pelos acoplamentos). O atrito é o coeficiente estático do OpenSim (0,8,
posto também no chão, pois o MuJoCo usa o maior do par). A lei do OpenSim
(`SmoothSphereHalfSpaceForce`: rigidez de Hertz 1e6, dissipação de Hunt-Crossley
2 s/m, atrito dinâmico e viscoso) **não dá para converter 1:1**: a rigidez de contato
do MuJoCo é por unidade de massa efetiva, não uma lei de força. Por isso as esferas
usam os padrões do próprio MuJoCo, escritos na config como
`mujoco.foot_contact_solref` [0,02, 1] e `foot_contact_solimp` [0,9, 0,95, 0,001]: uma
esfera carregada afunda cerca de 0,4 mm qualquer que seja a carga, contra 2 a 25 mm
(dependendo da carga) no OpenSim, então os pés no MuJoCo são bem mais rígidos. Nada
do que este programa calcula depende disso (poses, ajustes e cargas nos acoplamentos
são estáticos); só importa se você simular marcha com contato do pé no MuJoCo, e aí
vale ajustar esses dois valores para o seu caso.

**O que o backend MuJoCo ainda não tem** em relação ao OpenSim:

| Falta no MuJoCo | Hoje | Caminho possível |
|---|---|---|
| Cuffs `sliding` e `contact`, pé `plate_contact`, `expressions` customizadas | recusados com mensagem listando cada item; ocultos no visualizador MuJoCo | `sliding`: junta deslizante ao longo do osso + hinge de torção com `frictionloss` (atrito de Coulomb nativo); `contact` / `plate_contact`: geometria de verdade (almofadas contra cápsulas do membro, caixa da placa contra o chão) |
| Músculos | o MJCF tem só o esqueleto e os atuadores de coordenada | MyoConverter numa máquina Linux (ver abaixo) |
| Lei de contato do pé | contatos macios do MuJoCo com parâmetros padrão, bem mais rígidos que no OpenSim (ver Contatos) | calibrar `foot_contact_solref` / `solimp` contra marcha no OpenSim |
| Exemplo Moco | só OpenSim | sem equivalente de colocação direta no MuJoCo |
| Comando `fit` | só `.osim` (o `forces` e o visualizador do MuJoCo ajustam internamente) | gravar o ajuste do MuJoCo num `.mot`, se preciso |
| Limites suaves das juntas do exo | mola com zona morta, sem a suavização de 2° e sem amortecimento fora da faixa | amortecimento no tendão |
| Patela | segue o joelho por ajuste quártico, ~1,5° de diferença (não carrega o exo) | ajuste de ordem maior |
| Dinâmica direta | conferida só com o humano travado (exo pendurado assenta, ±1–2%); marcha com contato e simulação para frente não validadas (níveis 6–7 do plano) | validação contra simulações do OpenSim |

**Validação** (`tests/test_mujoco.py`, pulado sem `mujoco`):

* o humano convertido gera o mesmo layout do exo (IR) que o OpenSim (< 1e-4), também
  nos presets escalados; as poses dos corpos batem com o OpenSim em poses aleatórias
  (< 0,2 mm, < 0,05° exceto a patela);
* as cargas nos cuffs, cinto e amarração nas poses nomeadas do visualizador (em pé,
  sentado, agachado, meio agachamento, subir degrau) batem com o OpenSim nos presets
  5/50/95% e nos modelos linear, nonlinear e ring, com a mesma pose do exo e com o
  ajuste de cada simulador (dentro de 1% ou 0,5 N);
* as cargas ao longo do `walking1.mot` batem com o fluxo `fit` + `forces` do OpenSim:
  só elásticas (`--no-speeds`) dentro de 1% ou 0,5 N, e com amortecimento (padrão dos
  dois; aqui o amortecimento soma até 87 N) dentro de 2,2 N num pico de 151 N com todos
  os quadros (os dois usam velocidades por diferenças finitas, então a diferença cresce
  com o `--step`);
* contatos do pé: só as esferas do pé e o chão colidem, com o `solref` / `solimp`
  configurados e o atrito do OpenSim;
* o próprio MJCF: com o humano travado, o exo pendurado assenta com os acoplamentos
  carregando o seu peso (±1%) e welds dentro de 0,1 mm; um assentamento dinâmico
  termina no ajuste estático (±2%).

**Músculos** ainda não são convertidos. O caminho planejado é o MyoConverter
(trajetos e parâmetros dos músculos otimizados contra o OpenSim). O ambiente fixo
dele (Python 3.10, OpenSim 4.4.1, MuJoCo 2.3.7) não existe no ambiente de testes
automáticos, e com as versões atuais o primeiro passo entra em laço nas juntas weld
do pé do `subject_walk_contact.osim`; ele tem que rodar numa máquina Linux com o
próprio ambiente conda e depois ser juntado ao MJCF (corpos e frames já batem).

## Testes

```bash
python -m pytest
```

Os testes precisam do OpenSim (a maioria deles, e todos os testes MuJoCo, comparam com
ele); os testes MuJoCo são pulados quando o `mujoco` não está instalado. Inclui contratos da API do OpenSim (comportamentos não documentados dos quais o
pacote depende; passam em 4.5 e 4.6), build de todos os presets com pré-carga zero,
respostas físicas (desalinhamento, cuff não-linear, modos do pé) e um teste
dinâmico: com o humano travado, o exo pendurado assenta e a força total nos
acoplamentos iguala o peso do exo (±3%). `test_ir.py` roda o layout num processo
em que o OpenSim não pode ser importado e verifica a IR e sua emissão no OpenSim;
`test_viewer_session.py` exercita as duas sessões do visualizador sem navegador (a
MuJoCo contra a OpenSim: cena, poses prontas, cargas em movimento, exportação).
`test_mujoco.py` confere o backend MuJoCo contra o OpenSim (ver
[Backend MuJoCo](#backend-mujoco)).

## Problemas de ambiente

Verificados no `opensim46` desta máquina (o `import exo_builder` resolve os três):

1. O `opensim` traz `libblas.dll`/`liblapack.dll` próprias; com numpy importado
   antes, o Simbody usa as do MKL e `assemble()` dá *access violation*.
2. `C:\OpenSim 4.5\bin` está no PATH do sistema (e recebeu os DLLs do CoinHSL em
   8/mai). O CasADi do 4.6 carregava o plugin Ipopt do 4.5 → *Plugin 'ipopt' is not
   found* (WIN32 127). Correção: `CASADIPATH`.
3. O MKL do conda usa um `libiomp5md.dll` que é um *shim* do llvm-openmp
   (repassa para o `libomp.dll` daquela pasta do 4.5); o Ipopt/MUMPS do 4.6 precisam
   do OpenMP da Intel → WIN32 182. Correção: `MKL_THREADING_LAYER=SEQUENTIAL`
   antes do `import opensim`.

Limpeza definitiva (opcional, decisão sua): tirar `C:\OpenSim 4.5\bin` do PATH do
sistema. O HSL pode continuar sendo usado no outro projeto apontando para a pasta
dele explicitamente.

## Armadilhas da API do OpenSim (verificadas)

* Adicionar qualquer componente invalida o System → `opensim_backend/human.py` tira um snapshot da pose antes.
* `safeDownCast(obj.clone())` deixa ponteiro pendurado → aborta o Python.
* Nomes de coordenada duplicados são aceitos em silêncio (bug `q_rz`/`q_ry` do legado) → o builder verifica.
* `BushingForce.getRecordValues`: força/torque no corpo do frame1 e frame2, no ground, torque em torno da **origem do corpo**.
* `ExpressionBasedBushingForce.getRecordValues`: mesmo layout, mas o torque é em torno da **origem dos frames** (frame1 / frame2). Até esta versão a análise o deslocava como se fosse em torno da origem do corpo, então os momentos dos acoplamentos `nonlinear` estavam errados em r × F.
* `FreeJoint`: velocidade ≠ derivada da coordenada e o Moco não aceita → raízes usam `CustomJoint` 6-DOF.
* Coordenadas de `CustomJoint` só existem depois de `model.addJoint`.

## Limitações / próximos passos

* Joelho do exo é pino; o *walker knee* humano acopla rotação/adução → forças de
  incompatibilidade (~100 N ML na canela na marcha) com o exo completo. É física do
  modelo, mas vale estudar DOFs passivos extras ou rigidezes.
* Rigidez/amortecimento não-sagitais, cinto e amarração são estimativas.
* A pose default do modelo humano penetra o chão; para simular com `plate_contact`
  é preciso partir de uma pose de equilíbrio.

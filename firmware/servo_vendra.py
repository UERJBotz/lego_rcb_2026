try:
    from time import sleep_ms
except ImportError:
    from time import sleep

    def sleep_ms(milliseconds):
        sleep(milliseconds / 1000)


class ServoVendra:
    """Controla a placa Vendra por UART half-duplex a 250000 baud.

    A UART deve estar configurada pelo chamador e ligada a uma interface
    compatível com o barramento serial de um fio da placa. As posições usam
    a escala nativa da placa (0-1023), não graus.
    """

    ID_BROADCAST = 254
    TAMANHO_PACOTE = 6
    BAUD_RATE = 250000
    COMANDO_CALIBRACAO = 65000
    COMANDO_CONSULTA = 65001
    TEMPO_DETECTA_TRAVA_MIN = 1000
    TEMPO_DETECTA_TRAVA_MAX = 5000

    def __init__(self, uart, id_equipamento, tentativas=3, timeout_ms=20):
        if not 0 <= id_equipamento < self.ID_BROADCAST:
            raise ValueError("ID do servo deve estar entre 0 e 253")
        if tentativas < 1:
            raise ValueError("tentativas deve ser maior que zero")
        if timeout_ms < 1:
            raise ValueError("timeout_ms deve ser maior que zero")

        self.uart = uart
        self.id_equipamento = id_equipamento
        self.tentativas = tentativas
        self.timeout_ms = timeout_ms
        self.ultima_posicao = None

    @staticmethod
    def _calcular_crc(dados):
        crc = 0
        for byte in dados:
            crc ^= byte
        return crc & 0xFF

    def _montar_pacote(self, posicao, potencia, zona_morta):
        posicao = max(0, min(1023, int(posicao)))
        potencia = max(0, min(255, int(potencia)))
        zona_morta = max(0, min(255, int(zona_morta)))
        pacote = bytearray((
            self.id_equipamento,
            (posicao >> 8) & 0xFF,
            posicao & 0xFF,
            potencia,
            zona_morta,
        ))
        pacote.append(self._calcular_crc(pacote))
        return bytes(pacote)

    def _montar_pacote_comando(self, comando, valor=0):
        comando = max(0, min(0xFFFF, int(comando)))
        valor = max(0, min(0xFFFF, int(valor)))
        pacote = bytearray((
            self.id_equipamento,
            (comando >> 8) & 0xFF,
            comando & 0xFF,
            (valor >> 8) & 0xFF,
            valor & 0xFF,
        ))
        pacote.append(self._calcular_crc(pacote))
        return bytes(pacote)

    def _descartar_entrada(self):
        while True:
            disponiveis = self.uart.any()
            if not disponiveis or not self.uart.read(disponiveis):
                break

    def _ler_exatamente(self, tamanho):
        dados = bytearray()
        for _ in range(self.timeout_ms):
            restante = tamanho - len(dados)
            trecho = self.uart.read(restante)
            if trecho:
                dados.extend(trecho)
                if len(dados) >= tamanho:
                    break
            else:
                sleep_ms(1)
        return bytes(dados)

    def _parsear_resposta(self, dados):
        if len(dados) != self.TAMANHO_PACOTE:
            return None
        return {
            "id": dados[0],
            "posicao": (dados[1] << 8) | dados[2],
            "potencia": dados[3],
            "zona_morta": dados[4],
        }

    def _transacao(self, pacote, tentativas=None):
        quantidade = self.tentativas if tentativas is None else tentativas
        for _ in range(quantidade):
            self._descartar_entrada()
            enviados = self.uart.write(pacote)
            if enviados != len(pacote):
                raise OSError("UART não enviou o pacote completo")

            flush = getattr(self.uart, "flush", None)
            if flush is not None:
                flush()

            primeiro_pacote = self._ler_exatamente(self.TAMANHO_PACOTE)
            if primeiro_pacote == pacote:
                resposta = self._ler_exatamente(self.TAMANHO_PACOTE)
            else:
                resposta = primeiro_pacote
            resultado = self._parsear_resposta(resposta)
            if resultado is not None and resultado["id"] == self.id_equipamento:
                return resultado

            sleep_ms(2)
        return None

    @classmethod
    def buscar_servos(cls, uart, timeout_ms=50, progresso=None):
        """Varre IDs 0-253 e devolve os servos que responderem.

        A busca envia posição 512 com potência 0; como no driver original,
        isso desliga o motor de cada servo encontrado. Se fornecido, progresso
        é chamado a cada 16 IDs com a quantidade já verificada.
        """
        encontrados = []
        for id_equipamento in range(cls.ID_BROADCAST):
            servo = cls(uart, id_equipamento, tentativas=1, timeout_ms=timeout_ms)
            resultado = servo.envia_comando(512, potencia=0, zona_morta=5)
            if resultado is not None:
                encontrados.append({
                    "id": resultado["id"],
                    "posicao": resultado["posicao"],
                })
            if progresso is not None and (id_equipamento + 1) % 16 == 0:
                progresso(id_equipamento + 1)
        return encontrados

    def envia_comando(self, posicao, potencia=255, zona_morta=5, tentativas=None):
        pacote = self._montar_pacote(posicao, potencia, zona_morta)
        return self._transacao(pacote, tentativas)

    def angle(self, graus, potencia=255, zona_morta=5, wait=0,
              refresh_interval_ms=None):
        posicao = int((graus / 270) * 1023)
        if refresh_interval_ms is not None:
            refresh_interval_ms = int(refresh_interval_ms)
            if refresh_interval_ms < 1:
                raise ValueError("refresh_interval_ms deve ser maior que zero")

        self.move_servo(posicao, potencia, zona_morta)
        if refresh_interval_ms is None:
            sleep_ms(wait)
        else:
            restante = max(0, int(wait))
            while restante > 0:
                intervalo = min(refresh_interval_ms, restante)
                sleep_ms(intervalo)
                restante -= intervalo
                if restante > 0:
                    self.move_servo(posicao, potencia, zona_morta)
        return self.ultima_posicao

    def move_servo(self, posicao, potencia=255, zona_morta=5):
        resultado = self.envia_comando(posicao, potencia, zona_morta)
        if resultado is None:
            return None
        self.ultima_posicao = resultado["posicao"]
        return self.ultima_posicao

    def consulta_posicao(self, tentativas=None):
        pacote = self._montar_pacote_comando(self.COMANDO_CONSULTA)
        resultado = self._transacao(pacote, tentativas)
        if resultado is None:
            return None
        self.ultima_posicao = resultado["posicao"]
        return self.ultima_posicao

    def fechar_e_segurar(self, graus, potencia=255, zona_morta=5,
                         intervalo_ms=50, leituras_estaveis=3, timeout_ms=4000):
        """Fecha até a posição parar de mudar e adota essa posição como alvo."""
        intervalo_ms = int(intervalo_ms)
        leituras_estaveis = int(leituras_estaveis)
        timeout_ms = int(timeout_ms)
        if intervalo_ms < 1:
            raise ValueError("intervalo_ms deve ser maior que zero")
        if leituras_estaveis < 1:
            raise ValueError("leituras_estaveis deve ser maior que zero")
        if timeout_ms < 1:
            raise ValueError("timeout_ms deve ser maior que zero")

        alvo = int((graus / 270) * 1023)
        atual = self.move_servo(alvo, potencia, zona_morta)
        if atual is None:
            return None

        anterior = None
        estaveis = 0
        decorrido = 0
        while decorrido < timeout_ms:
            espera = min(intervalo_ms, timeout_ms - decorrido)
            sleep_ms(espera)
            decorrido += espera

            atual = self.consulta_posicao()
            if atual is None:
                return None
            if atual == anterior:
                estaveis += 1
            else:
                estaveis = 1
            if estaveis >= leituras_estaveis:
                break
            anterior = atual

        return self.move_servo(atual, potencia, zona_morta)

    def calibrar_tempo_detecta_trava(self, tempo_ms, tentativas=3):
        """Configura o timeout de detecção de travamento no firmware compatível.

        Só é suportado pelo firmware unificado da placa Vendra. O valor permitido
        é de 1000 a 5000 ms; o ajuste é gravado pela placa em EEPROM.
        """
        tempo_ms = int(tempo_ms)
        if not self.TEMPO_DETECTA_TRAVA_MIN <= tempo_ms <= self.TEMPO_DETECTA_TRAVA_MAX:
            raise ValueError("tempo_ms deve estar entre 1000 e 5000")
        if tentativas < 1:
            raise ValueError("tentativas deve ser maior que zero")

        pacote = self._montar_pacote_comando(self.COMANDO_CALIBRACAO, tempo_ms)
        for _ in range(tentativas):
            resultado = self._transacao(pacote, tentativas=1)
            if resultado is not None and resultado["posicao"] == self.COMANDO_CALIBRACAO:
                return True
            sleep_ms(2)
        return False

    def off(self):
        self.para_servo()

    def para_servo(self):
        return self.move_servo(512, potencia=0)

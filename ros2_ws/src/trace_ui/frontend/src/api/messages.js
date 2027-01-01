// 이용객 화면의 문구. 값의 순서는 LANGUAGES와 같고 {이름}은 표시할 때 값으로 바꾼다.
// 한국어 외의 문구는 원어민 검수를 받지 않았다.
export const LANGUAGES = [["ko", "한국어"], ["en", "English"], ["zh", "中文"], ["ja", "日本語"], ["fr", "Français"], ["es", "Español"]];

export const MESSAGES = {
  page: ["TRACE | 분실물 찾기", "TRACE | Lost item search", "TRACE | 寻找失物", "TRACE | 落とし物さがし", "TRACE | Objets perdus", "TRACE | Objetos perdidos"],
  customer: ["이용객", "Visitor", "旅客", "お客様", "Voyageur", "Viajero"],
  staff: ["직원", "Staff", "工作人员", "スタッフ", "Personnel", "Personal"],
  online: ["실시간 연결", "Connected", "已连接", "接続中", "Connecté", "Conectado"],
  offline: ["다시 연결 중", "Reconnecting", "正在重新连接", "再接続中", "Reconnexion", "Reconectando"],
  connecting: ["연결 중", "Connecting", "连接中", "接続しています", "Connexion", "Conectando"],
  waiting: ["대기", "Waiting", "等待", "待機", "En attente", "En espera"],
  ended: ["종료", "Ended", "已结束", "終了", "Terminé", "Finalizado"],
  noStatus: ["탐색 상태를 기다리고 있습니다.", "Waiting for the search status.", "正在等待搜索状态。", "捜索状況を待っています。", "En attente de l'état de la recherche.", "Esperando el estado de la búsqueda."],
  requestEnded: ["요청이 종료되었습니다.", "Your request has ended.", "您的请求已结束。", "リクエストは終了しました。", "Votre demande est terminée.", "Su solicitud ha finalizado."],
  occupied: ["다른 요청을 처리하고 있습니다. 잠시 후 다시 신고해 주세요.", "Another request is in progress. Please try again shortly.", "正在处理其他请求，请稍后再试。", "別のリクエストを処理しています。しばらくしてからお試しください。", "Une autre demande est en cours. Veuillez réessayer dans un instant.", "Hay otra solicitud en curso. Inténtelo de nuevo en unos minutos."],
  myRequest: ["내 요청: {text}", "Your request: {text}", "我的请求：{text}", "あなたのリクエスト：{text}", "Votre demande : {text}", "Su solicitud: {text}"],
  // 관제 문구는 한국어라, 다른 언어에서는 단계에 맞는 아래 문구를 대신 보여 준다.
  statusReady: ["탐색 요청을 기다립니다.", "Ready for your request.", "可以提交请求。", "リクエストを受け付けています。", "Prêt à recevoir votre demande.", "Listo para recibir su solicitud."],
  statusSearch: ["로봇이 찾고 있습니다.", "The robots are searching.", "机器人正在寻找。", "ロボットが探しています。", "Les robots cherchent votre objet.", "Los robots están buscando su objeto."],
  statusCandidate: ["물건을 발견했습니다. 사진을 확인해 주세요.", "We found an item. Please check the photo.", "发现了物品，请确认照片。", "物を見つけました。写真をご確認ください。", "Un objet a été trouvé. Veuillez vérifier la photo.", "Hemos encontrado un objeto. Compruebe la foto."],
  statusComing: ["안내 로봇이 오고 있습니다.", "The guide robot is on its way.", "引导机器人正在赶来。", "案内ロボットが向かっています。", "Le robot guide arrive.", "El robot guía está en camino."],
  statusGuide: ["로봇이 물건이 있는 곳으로 안내하고 있습니다.", "The robot is guiding you to the item.", "机器人正在带您前往物品所在位置。", "ロボットが物のある場所へご案内しています。", "Le robot vous guide vers l'objet.", "El robot le guía hasta el objeto."],
  statusArrived: ["물건이 있는 곳에 도착했습니다.", "You have arrived at the item.", "已到达物品所在位置。", "物のある場所に到着しました。", "Vous êtes arrivé près de l'objet.", "Ha llegado al lugar del objeto."],
  statusNotFound: ["물건을 찾지 못했습니다.", "We could not find the item.", "未找到物品。", "物は見つかりませんでした。", "L'objet n'a pas été trouvé.", "No hemos encontrado el objeto."],
  statusStopped: ["찾기가 중단되었습니다.", "The search was stopped.", "搜索已中止。", "捜索は中止されました。", "La recherche a été interrompue.", "La búsqueda se ha detenido."],
  statusBlocked: ["길이 막혀 로봇이 돌아왔습니다.", "The path was blocked and the robots returned.", "道路受阻，机器人已返回。", "道がふさがれていたため、ロボットが戻りました。", "Le passage était bloqué et les robots sont revenus.", "El camino estaba bloqueado y los robots han regresado."],
  statusFault: ["로봇을 점검하고 있습니다. 잠시 기다려 주세요.", "We are checking the robots. Please wait.", "正在检查机器人，请稍候。", "ロボットを点検しています。お待ちください。", "Les robots sont en cours de vérification. Veuillez patienter.", "Estamos revisando los robots. Espere, por favor."],
  guard: ["현장 로봇이 지금 물건을 확인하지 못하고 있습니다. 다른 물체에 가려졌을 수 있습니다. 안내는 계속 진행합니다.", "The robot at the scene cannot see the item right now. It may be hidden behind something. We will keep guiding you.", "现场机器人目前看不到该物品，可能被其他物体挡住了。引导将继续进行。", "現場のロボットが物を確認できていません。何かに隠れている可能性があります。ご案内は続けます。", "Le robot sur place ne voit pas l'objet pour le moment. Il est peut-être caché. Le guidage continue.", "El robot del lugar no ve el objeto en este momento. Puede estar tapado. La guía continúa."],
  reopen: ["진행 중인 내 요청 보기", "View my current request", "查看我正在进行的请求", "進行中のリクエストを見る", "Voir ma demande en cours", "Ver mi solicitud en curso"],
  title: ["분실물 찾기", "Find a lost item", "寻找失物", "落とし物をさがす", "Trouver un objet perdu", "Buscar un objeto perdido"],
  oneItem: ["한 번에 한 가지 물건만 알려 주세요.", "Please report one item at a time.", "每次请只填写一件物品。", "一度に一つの物だけ入力してください。", "Veuillez signaler un seul objet à la fois.", "Indique un solo objeto cada vez."],
  item: ["물건 종류", "Item", "物品种类", "物の種類", "Objet", "Objeto"],
  itemHint: ["예) 가방", "e.g. Backpack", "例：双肩包", "例：リュック", "ex. : Sac à dos", "p. ej. Mochila"],
  color: ["색상 (선택)", "Color (optional)", "颜色（选填）", "色（任意）", "Couleur (facultatif)", "Color (opcional)"],
  colorHint: ["예) 검정", "e.g. Black", "例：黑色", "例：黒", "ex. : Noir", "p. ej. Negro"],
  features: ["특징 (선택)", "Details (optional)", "特征（选填）", "特徴（任意）", "Détails (facultatif)", "Detalles (opcional)"],
  featuresHint: ["예) 어깨끈에 흰 키링", "e.g. White key ring on the strap", "例：背带上有白色钥匙扣", "例：肩ひもに白いキーホルダー", "ex. : Porte-clés blanc", "p. ej. Llavero blanco"],
  count: ["{length} / {limit}자", "{length} / {limit} characters", "{length} / {limit} 字", "{length} / {limit} 文字", "{length} / {limit} caractères", "{length} / {limit} caracteres"],
  tooLong: ["종류, 색상, 특징을 합쳐 {limit}자 이내로 적어 주세요.", "Please keep item, color and details within {limit} characters in total.", "种类、颜色和特征合计请不超过 {limit} 字。", "種類、色、特徴は合わせて {limit} 文字以内で入力してください。", "Objet, couleur et détails : {limit} caractères maximum au total.", "Objeto, color y detalles: máximo {limit} caracteres en total."],
  zones: ["방문한 구역 (방문한 순서대로)", "Zones you visited (in order)", "去过的区域（按顺序）", "訪れたエリア（順番どおり）", "Zones visitées (dans l'ordre)", "Zonas visitadas (en orden)"],
  zonesHint: ["다녀온 순서대로 구역을 고르거나 지도에서 지나간 곳을 눌러 주세요. 이 순서대로 먼저 찾습니다.", "Select zones in the order you visited them, or tap places on the map. We search in this order first.", "请按去过的顺序选择区域，或点击地图上经过的地方。我们会先按此顺序寻找。", "訪れた順にエリアを選ぶか、地図で通った場所を押してください。この順番で先に探します。", "Choisissez les zones dans l'ordre de votre visite ou touchez la carte. Nous chercherons d'abord dans cet ordre.", "Elija las zonas en el orden en que las visitó o toque el mapa. Buscaremos primero en ese orden."],
  zone: ["탐색 구역 {name}", "Zone {name}", "区域 {name}", "エリア {name}", "Zone {name}", "Zona {name}"],
  lostAt: ["잃어버린 시각", "When you lost it", "丢失时间", "なくした時刻", "Heure de la perte", "Hora de la pérdida"],
  wait: ["기다릴 장소", "Where you will wait", "等候地点", "待つ場所", "Lieu d'attente", "Lugar de espera"],
  wait_desk: ["안내 데스크", "Information desk", "问讯处", "案内デスク", "Point d'information", "Mostrador de información"],
  submit: ["분실물 찾기", "Start search", "开始寻找", "さがす", "Lancer la recherche", "Iniciar búsqueda"],
  progress: ["내 요청", "My request", "我的请求", "リクエスト内容", "Ma demande", "Mi solicitud"],
  receipt: ["접수번호 {number}", "Receipt no. {number}", "受理编号 {number}", "受付番号 {number}", "N° de demande {number}", "N.º de solicitud {number}"],
  home: ["처음 화면으로", "Back to start", "返回首页", "最初の画面へ", "Retour à l'accueil", "Volver al inicio"],
  candidate: ["찾으시는 물건이 맞나요?", "Is this your item?", "这是您要找的物品吗？", "お探しの物ですか？", "Est-ce votre objet ?", "¿Es este su objeto?"],
  photo: ["발견한 물건 사진", "Photo of the item found", "发现的物品照片", "見つかった物の写真", "Photo de l'objet trouvé", "Foto del objeto encontrado"],
  photoMissing: ["사진을 불러오지 못했습니다. 직원에게 문의해 주세요.", "The photo could not be loaded. Please ask a staff member.", "无法加载照片，请咨询工作人员。", "写真を読み込めませんでした。スタッフにお尋ねください。", "La photo n'a pas pu être chargée. Adressez-vous au personnel.", "No se pudo cargar la foto. Consulte al personal."],
  foundAt: ["{zone}에서 발견했습니다.", "Found in {zone}.", "在{zone}发现。", "{zone}で見つかりました。", "Trouvé : {zone}.", "Encontrado en: {zone}."],
  no: ["아니요", "No", "不是", "いいえ", "Non", "No"],
  yes: ["맞아요", "Yes, it's mine", "是的", "はい", "Oui, c'est le mien", "Sí, es mío"],
  retryTitle: ["계속 찾아볼까요?", "Keep searching?", "要继续寻找吗？", "もう一度さがしますか？", "Continuer la recherche ?", "¿Seguir buscando?"],
  retryText: ["길이 막혀 로봇이 돌아왔습니다. 다시 찾으면 입력하신 내용 그대로 새로 접수합니다.", "The path was blocked and the robots returned. We can search again with the same details.", "道路受阻，机器人已返回。再次寻找时将使用相同的内容重新提交。", "道がふさがれていたため、ロボットが戻りました。同じ内容でもう一度受け付けます。", "Le passage était bloqué et les robots sont revenus. Nous pouvons relancer la recherche avec les mêmes informations.", "El camino estaba bloqueado y los robots han regresado. Podemos buscar de nuevo con los mismos datos."],
  retryLeft: ["남은 횟수 {count}번", "Tries left: {count}", "剩余次数：{count}", "残り回数：{count}", "Essais restants : {count}", "Intentos restantes: {count}"],
  giveUp: ["그만 찾기", "Stop searching", "停止寻找", "さがすのをやめる", "Arrêter", "Dejar de buscar"],
  retry: ["다시 찾기", "Search again", "再次寻找", "もう一度さがす", "Chercher à nouveau", "Buscar de nuevo"],
  arrivedTitle: ["물건을 찾으셨나요?", "Did you find your item?", "找到您的物品了吗？", "物は見つかりましたか？", "Avez-vous trouvé votre objet ?", "¿Ha encontrado su objeto?"],
  arrivedText: ["답해 주시면 요청이 끝나고 다른 물건도 신고할 수 있습니다.", "Your answer ends this request. You can then report another item.", "回答后本次请求结束，您可以继续申报其他物品。", "お答えいただくとリクエストが終わり、別の物も届け出できます。", "Votre réponse termine la demande. Vous pourrez ensuite signaler un autre objet.", "Su respuesta finaliza la solicitud. Después podrá indicar otro objeto."],
  missing: ["물건이 없어요", "It's not here", "物品不在这里", "物がありません", "Il n'est pas là", "No está aquí"],
  received: ["물건을 찾았어요", "I found it", "找到了", "見つかりました", "Je l'ai trouvé", "Lo he encontrado"],
  departTitle: ["안내 로봇이 도착했습니다", "The guide robot is here", "引导机器人已到达", "案内ロボットが到着しました", "Le robot guide est arrivé", "El robot guía ha llegado"],
  departText: ["준비되면 출발을 눌러 주세요. 로봇이 물건 근처까지 안내합니다.", "Press the button when you are ready. The robot will guide you to the item.", "准备好后请按出发，机器人会带您到物品附近。", "準備ができたら出発を押してください。ロボットが物の近くまでご案内します。", "Appuyez quand vous êtes prêt. Le robot vous guidera jusqu'à l'objet.", "Pulse cuando esté listo. El robot le guiará hasta el objeto."],
  depart: ["출발 확인", "Start guiding", "出发", "出発する", "Démarrer", "Empezar"],
  map: ["탐색 지도", "Search map", "搜索地图", "捜索マップ", "Carte de recherche", "Mapa de búsqueda"],
  clear: ["선택 지우기", "Clear", "清除选择", "選択を消す", "Effacer", "Borrar"],
  visited: ["방문 순서: {zones}", "Order: {zones}", "顺序：{zones}", "順番：{zones}", "Ordre : {zones}", "Orden: {zones}"],
  pointCount: [" · 고른 지점 {count}곳", " · Points: {count}", " · 地点：{count}", " · 地点：{count}", " · Points : {count}", " · Puntos: {count}"],
  mapHint: ["지도를 눌러 지점을 고를 수 있습니다.", "Tap the map to choose places.", "点击地图可选择地点。", "地図を押して場所を選べます。", "Touchez la carte pour choisir des lieux.", "Toque el mapa para elegir lugares."],
  needItem: ["물건 종류를 글자로 적어 주세요.", "Please enter the item name in letters.", "请用文字填写物品种类。", "物の種類を文字で入力してください。", "Indiquez l'objet en lettres.", "Escriba el nombre del objeto con letras."],
  needZone: ["방문한 구역이나 지도 지점을 골라 주세요.", "Please choose a zone or a place on the map.", "请选择去过的区域或地图上的地点。", "訪れたエリアか地図の場所を選んでください。", "Choisissez une zone ou un lieu sur la carte.", "Elija una zona o un lugar del mapa."],
  futureTime: ["잃어버린 시각은 현재보다 늦을 수 없습니다.", "The time cannot be in the future.", "丢失时间不能晚于现在。", "なくした時刻は現在より後にできません。", "L'heure ne peut pas être dans le futur.", "La hora no puede ser futura."],
  outside: ["탐색 구역 밖입니다. 색칠된 구역 안을 눌러 주세요.", "That is outside the search zones. Please tap a colored zone.", "该处不在搜索区域内，请点击有颜色的区域。", "捜索エリアの外です。色の付いたエリアを押してください。", "Hors des zones de recherche. Touchez une zone colorée.", "Está fuera de las zonas de búsqueda. Toque una zona de color."],
  required: ["이 칸을 채워 주세요.", "Please fill in this field.", "请填写此项。", "この欄を入力してください。", "Veuillez remplir ce champ.", "Rellene este campo."],
  submitted: ["분실물 탐색을 시작했습니다.", "The search has started.", "已开始寻找。", "捜索を始めました。", "La recherche a commencé.", "La búsqueda ha comenzado."],
  notTranslated: ["탐색을 시작했지만 물품 이름을 영어로 바꾸지 못했습니다. 이 화면을 직원에게 보여 주세요.", "The search has started, but we could not translate the item name. Please show this screen to a staff member.", "已开始寻找，但无法翻译物品名称。请将此画面出示给工作人员。", "捜索を始めましたが、物の名前を翻訳できませんでした。この画面をスタッフにお見せください。", "La recherche a commencé, mais le nom de l'objet n'a pas pu être traduit. Montrez cet écran au personnel.", "La búsqueda ha comenzado, pero no pudimos traducir el nombre del objeto. Muestre esta pantalla al personal."],
  refused: ["지금은 요청을 처리할 수 없습니다.", "We cannot do this right now. Please try again or ask a staff member.", "目前无法处理，请重试或咨询工作人员。", "今は処理できません。もう一度試すか、スタッフにお尋ねください。", "Action impossible pour le moment. Réessayez ou adressez-vous au personnel.", "No es posible en este momento. Inténtelo de nuevo o consulte al personal."],
  accepted: ["안내 로봇을 호출했습니다.", "The guide robot has been called.", "已呼叫引导机器人。", "案内ロボットを呼びました。", "Le robot guide a été appelé.", "Hemos llamado al robot guía."],
  rejected: ["다른 물건을 계속 찾습니다.", "We will keep searching.", "将继续寻找。", "引き続きさがします。", "La recherche continue.", "Seguiremos buscando."],
  departed: ["안내를 시작합니다.", "Guiding has started. Please follow the robot.", "开始引导，请跟随机器人。", "ご案内を始めます。ロボットについてきてください。", "Le guidage commence. Suivez le robot.", "Comienza la guía. Siga al robot."],
  gaveUp: ["찾기를 마쳤습니다. 필요하면 다시 신고해 주세요.", "The search has ended. You can report again if needed.", "搜索已结束，如有需要请重新申报。", "捜索を終わりました。必要であればもう一度届け出てください。", "La recherche est terminée. Vous pouvez refaire une demande.", "La búsqueda ha terminado. Puede volver a solicitarla."],
  thanks: ["확인했습니다. 다른 물건도 신고할 수 있습니다.", "Thank you. You can report another item.", "谢谢。您可以继续申报其他物品。", "ありがとうございます。別の物も届け出できます。", "Merci. Vous pouvez signaler un autre objet.", "Gracias. Puede indicar otro objeto."],
  leftToStaff: ["직원이 확인할 수 있게 요청을 남겼습니다.", "We have left your request for the staff to check.", "已将您的请求留给工作人员确认。", "スタッフが確認できるようにリクエストを残しました。", "Votre demande a été transmise au personnel.", "Hemos dejado su solicitud para que el personal la revise."],
  finished: ["요청을 마쳤습니다.", "Your request is complete.", "请求已完成。", "リクエストを終わりました。", "Votre demande est terminée.", "Su solicitud ha terminado."],
  contactTitle: ["물건을 찾지 못했습니다", "We could not find your item", "未找到您的物品", "物は見つかりませんでした", "Nous n'avons pas trouvé votre objet", "No hemos encontrado su objeto"],
  contactText: ["연락처를 남겨 주시면 나중에 찾았을 때 직원이 연락드릴 수 있습니다. 공항 유실물관리소에도 문의해 보세요.", "Leave your phone number and our staff can contact you if it is found later. Please also ask the airport lost and found office.", "请留下联系方式，日后找到时工作人员可与您联系。也请咨询机场失物招领处。", "連絡先を残していただくと、後で見つかったときにスタッフがご連絡できます。空港の遺失物取扱所にもお尋ねください。", "Laissez votre numéro : le personnel pourra vous contacter si l'objet est retrouvé. Adressez-vous aussi au bureau des objets trouvés.", "Deje su teléfono y el personal podrá avisarle si aparece más tarde. Pregunte también en la oficina de objetos perdidos."],
  blockedTitle: ["길이 계속 막혀 찾지 못했습니다", "The path is still blocked", "道路持续受阻，未能找到", "道がふさがれ続け、見つけられませんでした", "Le passage est toujours bloqué", "El camino sigue bloqueado"],
  blockedText: ["지금은 다시 찾을 수 없습니다. 연락처를 남기거나 가까운 직원에게 문의해 주세요.", "We cannot search again now. Please leave your phone number or ask a staff member nearby.", "目前无法再次寻找。请留下联系方式或咨询附近的工作人员。", "今はもう一度さがせません。連絡先を残すか、近くのスタッフにお尋ねください。", "Nous ne pouvons pas relancer la recherche. Laissez votre numéro ou adressez-vous au personnel.", "Ahora no podemos buscar de nuevo. Deje su teléfono o consulte al personal."],
  phone: ["연락처", "Phone number", "联系电话", "電話番号", "Numéro de téléphone", "Teléfono"],
  dial: ["국가번호", "Country code", "国家代码", "国番号", "Indicatif du pays", "Prefijo del país"],
  dialOther: ["기타 (직접 입력)", "Other (type it in)", "其他（直接输入）", "その他（直接入力）", "Autre (à saisir)", "Otro (escribir)"],
  phonePlain: ["국가번호 제외", "Without country code", "不含国家代码", "国番号を除く", "Sans l'indicatif", "Sin prefijo"],
  phoneFull: ["+국가번호 포함", "With + and country code", "含 + 和国家代码", "+ と国番号を含む", "Avec + et l'indicatif", "Con + y prefijo"],
  phoneCheck: ["전화번호를 확인해 주세요.", "Please check the phone number.", "请检查电话号码。", "電話番号をご確認ください。", "Vérifiez le numéro de téléphone.", "Compruebe el número de teléfono."],
  privacy: ["분실물 연락에만 쓰고 30일 뒤 삭제합니다.", "Used only to contact you about this item and deleted after 30 days.", "仅用于失物联系，30 天后删除。", "落とし物の連絡にだけ使い、30日後に削除します。", "Utilisé uniquement pour cet objet et supprimé après 30 jours.", "Solo se usa para este objeto y se borra a los 30 días."],
  skip: ["남기지 않고 마치기", "Finish without leaving it", "不留联系方式并结束", "残さずに終わる", "Terminer sans numéro", "Terminar sin dejarlo"],
  save: ["연락처 남기기", "Leave number", "留下联系方式", "連絡先を残す", "Laisser mon numéro", "Dejar teléfono"],
  saved: ["연락처를 저장했습니다. 물건을 찾으면 직원이 연락드리겠습니다.", "Your number is saved. Our staff will contact you if the item is found.", "已保存联系方式。找到物品后工作人员会与您联系。", "連絡先を保存しました。見つかったらスタッフがご連絡します。", "Votre numéro est enregistré. Le personnel vous contactera si l'objet est retrouvé.", "Hemos guardado su teléfono. El personal le avisará si aparece el objeto."],
  noServer: ["서버에 연결할 수 없습니다. 잠시 후 다시 시도해 주세요.", "Cannot reach the server. Please try again shortly.", "无法连接服务器，请稍后再试。", "サーバーに接続できません。しばらくしてからお試しください。", "Serveur injoignable. Veuillez réessayer.", "No se puede conectar con el servidor. Inténtelo de nuevo."],
  timeout: ["관제 응답이 늦어지고 있습니다.", "The robot system is not responding. Please ask a staff member.", "机器人系统没有响应，请咨询工作人员。", "ロボットシステムが応答していません。スタッフにお尋ねください。", "Le système des robots ne répond pas. Adressez-vous au personnel.", "El sistema de robots no responde. Consulte al personal."],
  reportSaved: ["신고는 저장됐습니다. ({number})", "Your report is saved. ({number})", "申报内容已保存。（{number}）", "届け出は保存されました。（{number}）", "Votre signalement est enregistré. ({number})", "Su aviso está guardado. ({number})"],
};

// 고른 언어는 이 탭에만 남긴다. 처음에는 한국어로 연다.
const stored = sessionStorage.getItem("trace.language");
export let language = LANGUAGES.some(([code]) => code === stored) ? stored : "ko";

export function setLanguage(code) {
  language = code;
  sessionStorage.setItem("trace.language", code);
}

// 지금 언어의 문구를 준다.
export function t(key, values = {}) {
  const text = MESSAGES[key][LANGUAGES.findIndex(([code]) => code === language)];
  return text.replace(/\{(\w+)\}/g, (_, name) => values[name]);
}

// data-text, data-hint, data-label이 붙은 요소의 글자를 지금 언어로 바꾼다.
export function translatePage() {
  document.documentElement.lang = language;
  document.title = t("page");
  for (const node of document.querySelectorAll("[data-text]")) node.textContent = t(node.dataset.text);
  for (const node of document.querySelectorAll("[data-hint]")) node.placeholder = t(node.dataset.hint);
  for (const node of document.querySelectorAll("[data-label]")) node.setAttribute(node.tagName === "IMG" ? "alt" : "aria-label", t(node.dataset.label));
}

import {language, t} from "/static/api/messages.js";

// 국가번호 선택과 전화번호 자동 구분. trace-demo의 연락처 입력 방식을 옮겼다.
const COUNTRIES = [["82", "대한민국", "KR"], ["1", "미국·캐나다", "US"], ["81", "일본", "JP"], ["86", "중국", "CN"], ["886", "대만", "TW"],
  ["852", "홍콩", "HK"], ["65", "싱가포르", "SG"], ["84", "베트남", "VN"], ["66", "태국", "TH"], ["63", "필리핀", "PH"], ["62", "인도네시아", "ID"],
  ["60", "말레이시아", "MY"], ["91", "인도", "IN"], ["44", "영국", "GB"], ["33", "프랑스", "FR"], ["49", "독일", "DE"], ["39", "이탈리아", "IT"],
  ["34", "스페인", "ES"], ["61", "호주", "AU"], ["64", "뉴질랜드", "NZ"], ["7", "러시아", "RU"], ["971", "아랍에미리트", "AE"]];
const KOREA = "010-[0-9]{4}-[0-9]{4}|(?:02|0[3-6][0-9]|070|01[16789])-[0-9]{3,4}-[0-9]{4}";
const GLOBAL = "[+][1-9][0-9]{7,14}";
// 국내에서 맨 앞에 붙이는 0을 국제번호에서는 빼는 나라들이다.
const DROP_ZERO = ["82", "81", "44", "33", "49", "61", "84", "66", "886"];

// 숫자만 입력해도 나라에 맞게 -를 넣는다. 숫자가 아닌 글자가 있으면 고치지 않고 형식 오류로 알린다.
export function formatPhone(raw, code) {
  const value = raw.trim().replace(/[\s()-]/g, "");
  if (!/^\d*$/.test(value)) return /^\+\d*$/.test(value) ? value : raw;
  if (code === "1") return [value.slice(0, 3), value.slice(3, 6), value.slice(6)].filter(Boolean).join("-");
  if (code !== "82") return value;
  const prefix = value.startsWith("02") ? 2 : 3;
  const tail = value.slice(prefix);
  if (!tail) return value;
  const middle = tail.length > 7 || value.startsWith("010") ? 4 : 3;
  return [value.slice(0, prefix), tail.slice(0, middle), tail.slice(middle)].filter(Boolean).join("-");
}

// 저장할 국제번호(+와 숫자)로 바꾼다. 이미 +로 시작하면 국가번호를 다시 붙이지 않는다.
export function internationalNumber(value, code) {
  if (value.startsWith("+")) return value;
  const digits = value.replace(/\D/g, "");
  return `+${code}${DROP_ZERO.includes(code) ? digits.replace(/^0/, "") : digits}`;
}

// 저장된 번호를 직원이 읽기 쉽게 보여 준다. 예) +82 10-1234-5678
export function showPhone(number) {
  if (number.startsWith("+82")) return `+82 ${formatPhone(`0${number.slice(3)}`, "82").slice(1)}`;
  if (number.startsWith("+1")) return `+1 ${formatPhone(number.slice(2), "1")}`;
  const code = COUNTRIES.map(([value]) => value).find((value) => number.startsWith(`+${value}`));
  return code ? `+${code} ${number.slice(code.length + 1)}` : number;
}

// 국가번호 목록과 번호 입력 칸을 연결한다.
export function setupPhone(dial, phone) {
  for (const [code] of COUNTRIES) dial.add(new Option("", code));
  dial.add(new Option("", ""));

  // 나라 이름과 입력 안내를 지금 언어로 바꾼다. 한국어 외의 나라 이름은 브라우저가 가진 이름을 쓴다.
  function relabel() {
    const names = new Intl.DisplayNames([language], {type: "region"});
    COUNTRIES.forEach(([code, name, region], index) => {
      dial.options[index].text = `+${code} ${language === "ko" ? name : names.of(region) + (code === "1" ? ` / ${names.of("CA")}` : "")}`;
    });
    dial.options[COUNTRIES.length].text = t("dialOther");
    update();
  }

  function update() {
    const code = dial.value;
    const local = code === "82" ? KOREA : code === "1" ? "[0-9]{3}-[0-9]{3}-[0-9]{4}" : `[0-9]{7,${15 - code.length}}`;
    phone.placeholder = code === "82" ? "010-1234-5678" : code === "1" ? "212-555-1234" : code ? t("phonePlain") : t("phoneFull");
    phone.pattern = code ? `(?:${local})|${GLOBAL}` : GLOBAL;
    phone.title = code ? t("phoneCheck") : "+358401234567";
  }
  dial.onchange = () => {
    // 나라를 바꾸면 이전 나라의 국제번호를 지운다.
    if (phone.value.startsWith("+") && dial.value && !phone.value.startsWith(`+${dial.value}`)) phone.value = "";
    phone.value = formatPhone(phone.value, dial.value);
    update();
  };
  phone.addEventListener("input", (event) => {
    if (event.isComposing) return;
    const raw = phone.value;
    const formatted = formatPhone(raw, dial.value);
    // +로 시작하는 번호를 붙여 넣으면 국가번호도 맞춰 고른다.
    if (formatted.startsWith("+") && formatted.length > 1) {
      dial.value = COUNTRIES.map(([code]) => code).find((code) => formatted.startsWith(`+${code}`)) || "";
      update();
    }
    if (raw === formatted) return;
    // 번호 중간을 고칠 때도 커서 앞의 숫자 개수를 유지한다.
    const digits = raw.slice(0, phone.selectionStart).replace(/[^0-9+]/g, "").length;
    phone.value = formatted;
    let position = 0;
    for (let seen = 0; position < formatted.length && seen < digits; position++) {
      if (/[0-9+]/.test(formatted[position])) seen++;
    }
    phone.setSelectionRange(position, position);
  });
  relabel();
  return relabel;
}

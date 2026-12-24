# Built-environment rules and robot-safety standards that bound stairs, ramps and unprotected drop-offs (Korea first, international comparison), as of 2026-12-11

Reading notes before the sections:

- **Source reliability tags.** `[official]` = read directly from a government or standards-body document (law.go.kr article pop-up or 별표 PDF, osha.gov, access-board.gov, gov.uk PDF, ISO/IEC preview). `[mirror]` = Korean statute text read through the third-party law mirror nepla.ai, because law.go.kr serves article bodies through scripts that the fetch tool could not read; the mirror's version header matched law.go.kr where I could compare (피난방화규칙: 시행 2026.10.6., 국토교통부령 제1631호 on both). `[secondary]` = blog, wiki, vendor page, paper or press article.
- Most Korean article text reached me through an automated page summariser, so **numbers are reliable but exact wording is not verbatim**; re-check the wording on law.go.kr before quoting a clause in a formal document.
- Angle conversions are mine: angle = atan(rise/run). 1/12 = 8.33% = 4.76°; 1/8 = 12.5% = 7.13°; 1/18 = 5.56% = 3.18°; 17% = 9.65°; 14% = 7.97°; 20% = 11.31°.
- Reference values for the robot in question: the current software threshold 11.3° = 20.0% = 1:5.0; the proposed threshold 8.5° = 14.9% = 1:6.7. Do not confuse 8.5° with the "8.5퍼센트" (= 4.86°) that appears in the parking rule.

## 1. Korean rules for stairs: 단높이, 단너비, 유효폭, 계단참, 난간

### Takeaway
In ordinary Korean buildings the binding numbers are: landing (계단참) at most every 3 m of rise and at least 1.2 m x 1.2 m, guard (난간) or wall only when the stair is higher than 1 m, clear width 1.5 m in primary and secondary schools and 1.2 m in most other buildings (0.6 m for minor stairs). Riser and tread are capped by the building rule only for schools (16 or 18 cm / 26 cm) and housing (18 / 26 cm); for offices and universities the cap comes from the accessibility rule (0.18 m / 0.28 m, about 32.7°).

### Cited Findings

**General buildings: 건축물의 피난·방화구조 등의 기준에 관한 규칙 제15조 (계단의 설치기준)**

- Current version is 시행 2026.10.6., 국토교통부령 제1631호 (2026.10.6. 일부개정) `[official header]` — [law.go.kr](https://www.law.go.kr/법령/건축물의피난·방화구조등의기준에관한규칙/제15조); article body read from `[mirror]` [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제1항제1호: a stair higher than 3 m needs a 계단참 with 유효너비 120 cm (1.2 m) or more within every 3 m of height `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제1항제2호: a stair and landing higher than 1 m (높이가 1미터를 넘는) need a 난간 on both sides; a wall or equivalent (벽 또는 이에 대치되는 것) counts `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제1항제3호: a stair wider than 3 m needs an intermediate 난간 within every 3 m of width, except when 단높이 is 15 cm or less and 단너비 is 30 cm or more (that exemption geometry is 26.6°) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제1항제4호: clear headroom (유효 높이) 2.1 m or more `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제2항, by use `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙); same numbers in `[secondary]` [04noti.com](https://04noti.com/%EA%B3%84%EB%8B%A8-%EC%84%B8%EB%B6%80-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80-%EB%8B%A8%EB%84%88%EB%B9%84-%EB%8B%A8%EB%86%92%EC%9D%B4-%EA%B3%84%EB%8B%A8%EB%84%88%EB%B9%84/):
  - 초등학교: 유효너비 150 cm (1.5 m) 이상, 단높이 16 cm 이하, 단너비 26 cm 이상 (steepest allowed pitch 31.6°)
  - 중·고등학교: 유효너비 150 cm 이상, 단높이 18 cm 이하, 단너비 26 cm 이상 (34.7°)
  - 문화 및 집회시설(공연장·집회장·관람장), 판매시설 등: 유효너비 120 cm 이상; no riser or tread limit stated
  - Other buildings, where the floors above have 거실 바닥면적 합계 200 m² 이상 (above ground) or the basement 거실 합계 100 m² 이상: 유효너비 120 cm 이상; no riser or tread limit stated. My reading: offices and universities fall here, because only 초등학교 and 중·고등학교 are named in the stricter items
  - 기타의 계단: 유효너비 60 cm (0.6 m) 이상
  - Workplace stairs under 산업안전보건법 follow 산업안전보건기준에 관한 규칙
  - 돌음계단 tread is measured 30 cm from the narrow end
- 제15조제4항 handrail (손잡이): round or oval section with 최대지름 3.2–3.8 cm, 5 cm or more off the wall, 85 cm (0.85 m) above the stair, extended 30 cm or more beyond the end of the flight `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 제15조제7항: a 직통계단 provided under 영 제34조제4항 단서 needs 유효너비 120 cm (공동주택) or 150 cm (other buildings); 제15조제8항 exempts special-purpose stairs such as machine-room and lookout-tower stairs `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- 법제처 법령해석 안건번호 18-0702 (회신 2018-12-07) on 제15조제2항제4호: a landing where the stair reverses must measure 120 cm or more in both 가로 and 세로; a 120 cm radius is not enough, and handrail and column widths are excluded from 유효너비 `[secondary copy of an official interpretation]` — [nepla.ai wiki](https://www.nepla.ai/wiki/국토와-건설-부동산/건설-건축-주거환경/-유권해석-건축물의-피난-방화구조-등의-기준에-관한-규칙-제15조-계단의-설치기준/-법제처-유권해석-계단참의-유효너비-측정-방법-건축물의-피난-방화구조-등의-기준에-관한-규칙-제15조제2항제4호-관련-g6w93gglenoj)
- Scope: 건축법 시행령 제48조제1항 applies the stair and corridor standards to buildings with 연면적 200 m² 초과 (version 시행 2026.11.12., 대통령령 제36817호) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축법-시행령)
- 제15조의2 (복도): corridors next to assembly-type rooms need 유효너비 1.5 m (under 500 m²), 1.8 m (500 to under 1,000 m²) or 2.4 m (1,000 m² or more) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)

**Guards on roofs and balconies: 건축법 시행령 제40조**

- 제40조제1항: a 난간 of 1.2 m or higher is required around an 옥상광장 or a 노대등 on the 2nd floor or higher (2층 이상인 층에 있는 노대등), unless the 노대등 cannot be entered. Version 시행 2026.11.12., 대통령령 제36817호 (2026.11.10. 일부개정) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축법-시행령)

**Housing complexes: 주택건설기준 등에 관한 규정 제16조 (계단), 제18조 (난간)**

- Version 시행 2026.11.07., 대통령령 제36308호 (2026.05.06. 일부개정) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)
- 제16조 table for stairs in buildings or outdoors within a 주택단지 `[secondary; the table did not render on the mirror]` — [04noti.com](https://04noti.com/%EA%B3%84%EB%8B%A8-%EC%84%B8%EB%B6%80-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80-%EB%8B%A8%EB%84%88%EB%B9%84-%EB%8B%A8%EB%86%92%EC%9D%B4-%EA%B3%84%EB%8B%A8%EB%84%88%EB%B9%84/):
  - 공동으로 사용하는 계단: 유효폭 120 cm 이상, 단높이 18 cm 이하, 단너비 26 cm 이상 (34.7°)
  - 세대내 계단: 75 cm / 20 cm 이하 / 24 cm 이상 (39.8°)
  - 건축물의 옥외계단: 90 cm (0.9 m) / 20 cm 이하 / 24 cm 이상 (39.8°)
- 제16조: a stair higher than 2 m (except 세대내계단) needs a landing 120 cm or more wide within every 2 m; 3 m for 기계실 or 물탱크실 stairs; 2.5 m for building-entrance stairs on the 1st floor only; stair surfaces must be slip-resistant `[mirror]` — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)
- 제18조: railings on buildings or outdoors in a 주택단지 must be 120 cm (1.2 m) or higher from the finished floor, 90 cm (0.9 m) allowed for interior stair railings, mid-stair railings and similar low-risk places; 간살 clear opening 10 cm or less `[mirror]` — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)
- Conflict: the secondary page says 제16조 also requires a 난간 on stairs higher than 1 m with no side walls — [04noti.com](https://04noti.com/%EA%B3%84%EB%8B%A8-%EC%84%B8%EB%B6%80-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80-%EB%8B%A8%EB%84%88%EB%B9%84-%EB%8B%A8%EB%86%92%EC%9D%B4-%EA%B3%84%EB%8B%A8%EB%84%88%EB%B9%84/); the mirror's current 제16조 and 제18조 text shows no such trigger — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)

**Accessible stairs: 장애인·노인·임산부 등의 편의증진 보장에 관한 법률 시행규칙 별표 1 제8호**

- 시행규칙 current version is 시행 2026.07.02., 보건복지부령 제1166호 (2026.04.01. 일부개정); earlier amendments 2025.12.17. and 2023.12.11. `[mirror]` — [nepla.ai](https://www.nepla.ai/law/장애인ㆍ노인ㆍ임산부-등의-편의증진-보장에-관한-법률-시행규칙)
- 별표 1 제8호, text marked <개정 2023. 12. 11.> `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol):
  - 계단 및 참의 유효폭 1.2 m 이상; 0.9 m allowed for outdoor escape stairs
  - 챌면 높이 0.18 m 이하, 디딤판 너비 0.28 m 이상, uniform within a flight (32.7° at the limits)
  - 챌면 기울기 60° 이상 from the tread; nosing projection under 3 cm
  - A level 참 within every 1.8 m of height is optional ("설치할 수 있다")
  - 손잡이 on both sides at 0.8–0.9 m
  - A 추락방지턱 of 2 cm or more under the railing on the stair side is optional
- Which buildings must provide these: 시행령 별표 2 (개정 2024. 5. 7.) marks "계단 또는 승강기" as 의무 for 학교 (대학 포함, 유치원 제외), 국가·지방자치단체 청사, 도서관 (1,000 m² 이상), 사무소 등 업무시설 (500 m² 이상) and most other 공공건물 및 공중이용시설 `[official PDF, read directly]` — [law.go.kr 별표 2](https://www.law.go.kr/LSW/flDownload.do?flSeq=140233133)

**Workplace stairs: 산업안전보건기준에 관한 규칙 제26–30조**

- Version 현행 2026.03.02. `[mirror]` — [nepla.ai](https://www.nepla.ai/law/산업안전보건기준에-관한-규칙)
- 제26조 strength 500 kg/m² with 안전율 4; 제27조 width 1 m or more (exceptions: 급유용·보수용·비상용, spiral, movable stairs under 1 m high); 제28조 a landing 1.2 m or more long within every 3 m of height on stairs over 3 m; 제29조 2 m clear headroom; 제30조 an 안전난간 on the open side of a stair 1 m or higher (높이 1미터 이상인 계단의 개방된 측면) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/산업안전보건기준에-관한-규칙)

### Inferences
- A legal mid-landing is only 1.2 m deep. A 1.6 m long body cannot stand on it aligned with the flight; about 0.4 m stays on the steps. On a half-turn (dog-leg) stair with two 1.2 m flights the landing is roughly 2.4 m x 1.2 m, so the body fits only crosswise. The test case "1.2 m wide flights separated by short landings" is the legal minimum for offices and universities, not an outlier.
- Flight length is bounded by the landing rule: at most 3 m of rise per flight in general buildings (16 risers at 18 cm = 2.88 m) and 2 m in housing (11 risers at 18 cm = 1.98 m).
- Expected pitch of code-compliant Korean stairs: about 26.6° (15/30 cm) to 34.7° (18/26 cm) in public buildings, up to 39.8° (20/24 cm) for outdoor and in-unit housing stairs. Office and university stairs have no riser or tread cap in 제15조, so steeper old stairs are legal unless the accessibility rule applies to that stair.
- Any stair of 1.0 m total height or less (5 risers at 18 cm = 0.90 m, 6 risers at 16.7 cm = 1.0 m) may legally have fully open sides. Entrance steps and short outdoor flights are therefore the most common unguarded stair edges.
- 제15조 gives a handrail height (85 cm) but, in the text retrieved, no minimum height or infill rule for the 난간 itself in non-housing buildings; only housing (120 / 90 cm, 10 cm openings) and roofs or upper balconies (1.2 m) have numbers. A rail-only guard with open space below it would still satisfy the text I saw.

### Gaps
- Official law.go.kr article bodies could not be opened for 피난방화규칙, 건축법 시행령, 주택건설기준 and 산업안전보건기준에 관한 규칙; numbers above come from the mirror and should be re-read on law.go.kr.
- The 주택건설기준 제16조 dimension table and the 피난방화규칙 제15조의2제1항 corridor-width table were not retrieved from an official source.
- 편의증진법 시행규칙 별표 1 was read in its 2023-12-11 form; I did not check whether the 2025-12-17 or 2026-04-01 amendments changed 제8호 or 제12호.
- No national rule on outdoor landscape stairs outside housing complexes was found: 조경설계기준 (KDS 34 series) text on stairs could not be located.

## 2. Korean rules for ramps and slopes: accessible ramps, parking ramps, sidewalks and roads

### Takeaway
Every codified walking or driving slope in Korea is below 11.3°: accessible ramps are 4.76° (1/12), exceptionally 7.13° (1/8); building ramps replacing stairs 7.13°; parking ramps 9.65° straight and 7.97° curved; local roads up to about 9.1–10.2°. Only temporary site walkways (up to 30°) are steeper. Accessible-ramp edge protection is weak: handrails are mandatory but the 5 cm edge curb is only recommended.

### Cited Findings

**Accessible ramps: 편의증진법 시행규칙 별표 1 제12호 (경사로), text marked <개정 2023. 12. 11.>** `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol)

- 유효폭 1.2 m 이상; 0.9 m allowed for extension, reconstruction or change of use where 1.2 m is difficult
- 기울기 12분의 1 이하 (8.33%, 4.76°)
- Relaxation to 8분의 1 (12.5%, 7.13°) only when all three hold: an existing (not new) facility, height 1 m or less where 1/12 is structurally difficult, and staff assistance always available
- A level 참 within every 0.75 m of rise; 1.5 m x 1.5 m or more at the start, end, turns and landings (on a straight ramp the landing may match the ramp width)
- 손잡이 on both sides when the ramp is 1.8 m or longer or 0.15 m or higher, with 0.3 m horizontal extensions; handrail height follows the corridor rule, 0.8–0.9 m
- Edge protection: a 추락방지턱 of 5 cm or more, or a side wall, on both sides is worded "설치할 수 있다", which the 별표's 비고 treats as a recommendation
- A paper on BF (장애물 없는 생활환경) certification lists the 5 cm 추락방지턱 as a condition for the "우수" grade, i.e. above the legal minimum `[secondary; seen only as a search excerpt]` — [koreascience.kr](https://koreascience.kr/article/JAKO202017561782752.pdf)

**Access routes and corridors: 별표 1 제1호, 제5호, 제7호** `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol)

- 접근로 유효폭 1.2 m 이상; 기울기 18분의 1 이하 (5.56%, 3.18°), relaxed to 12분의 1 (4.76°) where terrain makes it difficult
- 단차 on the access route 2 cm 이하; level difference between main entrance and passage 2 cm 이하
- Curb between access route and roadway 6–15 cm high
- Optional 1.5 m x 1.5 m passing bay every 50 m and resting landing every 30 m on continuous slopes
- 복도 유효폭 1.2 m 이상 (1.5 m with rooms on both sides); no level change allowed, otherwise a ramp

**Stage ramps: 편의증진법 시행령 별표 2 제3호가목(14)(나)**

- Where a stage in a 공연장, 집회장 or 강당 has a height difference, a ramp or wheelchair lift must be provided; a movable one is allowed where a fixed one is structurally difficult `[official PDF, read directly]` — [law.go.kr 별표 2](https://www.law.go.kr/LSW/flDownload.do?flSeq=140233133)
- Relaxed stage-ramp standard: 유효폭 0.9 m 이상, 기울기 8분의 1 이하 (7.13°); handrails may be omitted where they block the view, and then a 추락방지턱 of 5 cm or more is required on both sides. Provision added 2018.1.30., effective 2018.5.1. `[secondary]` — [04noti.com](https://04noti.com/%EB%AC%B4%EB%8C%80-%EA%B2%BD%EC%82%AC%EB%A1%9C-%EC%9D%98%EB%AC%B4-%EC%A0%81%EC%9A%A9-%EB%8C%80%EC%83%81-%EB%B0%8F-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80%EC%A0%81%EC%9A%A9%EC%8B%9C%EC%A0%90-%EA%B8%B0/)

**Ramps replacing stairs in buildings: 피난방화규칙 제15조제5항·제6항** `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)

- 경사도 1:8 (12.5%, 7.13°) 이하; rough or non-slip finish; clear width per the 편의증진법 standard
- 제6항 applies 제1항 to these ramps: landing every 3 m of height, guard or wall above 1 m, 2.1 m headroom

**Parking ramps: 주차장법 시행규칙 제6조제1항제5호** (시행 2026.7.27., 국토교통부령 제1604호) `[official]` — [law.go.kr](https://www.law.go.kr/lsLinkCommonInfo.do?lspttninfSeq=81561&chrClsCd=010202)

- 종단경사도 at most 17% (9.65°) on straight parts and 14% (7.97°) on curved parts of ramps in 지하식 or 건축물식 노외주차장
- Within a 3 m section the summary gave limits of 8.5% (4.86°) straight and 7% (4.00°) curved; a 완화구간 is defined as a section whose grade is half or less of the ramp's maximum, and car parks of 50 spaces or more must provide one per 별표 1
- Ramp lane width 3.3 m straight (6 m for two lanes) and 3.6 m curved (6.5 m for two lanes); clear height 2.3 m; rough surface
- A 연석 10–15 cm high set 30 cm or more from the ramp walls, counted in the lane width
- 제12호: car parks of 2 floors or more must have 추락방지 안전시설 (for vehicles)
- 노상주차장 may not be placed on roads with 종단경사도 over 4% (2.29°) `[search excerpt of the rule; article number not confirmed]` — [law.go.kr 주차장법 시행규칙](https://www.law.go.kr/LSW/lsInfoP.do?lsId=008238)

**Sidewalks and roads: 도로의 구조·시설 기준에 관한 규칙**

- Version 시행 2026.06.03., 국토교통부령 제1588호 (2026.06.02. 일부개정) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/도로의-구조ㆍ시설-기준에-관한-규칙)
- 제16조: a curb along the carriageway is 25 cm (0.25 m) high or less; sidewalk 유효폭 2 m, 1.5 m allowed on rural roads and urban 국지도로 where unavoidable; new paragraphs ⑤–⑦ (2026) require pedestrian safety facilities such as 방호울타리 on high-risk sidewalk sections `[mirror]` — [nepla.ai](https://www.nepla.ai/law/도로의-구조ㆍ시설-기준에-관한-규칙)
- 제28조제2항: sidewalk and bicycle-path cross slope 2% (1.15°) or less, up to 4% (2.29°) where unavoidable `[mirror]` — [nepla.ai](https://www.nepla.ai/law/도로의-구조ㆍ시설-기준에-관한-규칙)
- Roads inside housing complexes (주택건설기준 등에 관한 규정 제26조): 폭 7 m 이상 including a 보도 of 1.5 m, laid out for a design speed of 20 km/h or less `[mirror]` — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)
- 제25조 maximum 종단경사, from a transcription of the 2015 version (국토교통부령 제223호); the current table did not render: 국지도로 at 20–30 km/h 8% (4.57°) on flat land and 16% (9.09°) in 산지등; 소형차도로 at 20–30 km/h 10% (5.71°) and 17% (9.65°); 1 percentage point more is allowed where justified, i.e. up to 17–18% (9.65–10.20°) `[secondary transcription, old version]` — [ko.wikisource.org](https://ko.wikisource.org/wiki/도로의_구조·시설_기준에_관한_규칙)
- A 2015 comparison table of guidelines: sidewalk 종단 1/18 이하 (3.18°) and 횡단 1/25 이하 (2.29°) in both 도로안전시설 설치 및 관리 지침 and 교통약자법 시행규칙; BF manual 종단 1/18, 횡단 1/50 (1.15°); 연석경사로 유효폭 0.9 m 이상; 연석 높이 25 cm 이하 (지침) versus 16 cm 이하 (BF manual); grating gap 2 cm versus 1 cm `[secondary; read directly from the paper's Table 1]` — [koreascience.kr](https://koreascience.kr/article/JAKO201515964636019.pdf)
- 교통약자의 이동편의 증진법 시행규칙 is at 시행 2026.02.01., 국토교통부령 제1558호; its 별표 1 text was not served `[mirror]` — [nepla.ai](https://www.nepla.ai/law/교통약자의-이동편의-증진법-시행규칙)
- Bicycle paths (자전거 이용시설의 구조·시설 기준에 관한 규칙, 시행 2017.02.16.): cross slope 1.5–2.0%; safety facilities against leaving the path or falling are required at sharp curves and 낭떠러지, with no height or trigger numbers `[mirror]` — [nepla.ai](https://www.nepla.ai/law/자전거-이용시설의-구조ㆍ시설-기준에-관한-규칙)

**Temporary walkways at workplaces: 산업안전보건기준에 관한 규칙 제23조** `[mirror]` — [nepla.ai](https://www.nepla.ai/law/산업안전보건기준에-관한-규칙)

- 가설통로 slope 30° (57.7%) or less; non-slip structure above 15° (26.8%); guardrails where there is a fall risk; the slope limit does not apply to stairs or to passages under 2 m high with sturdy handrails

### Inferences
- Slope ladder of what legally exists in Korea, shallow to steep: sidewalk cross slope 1.15–2.29°; sidewalk or access route 3.18° (relaxed 4.76°); accessible ramp 4.76°; outdoor-robot certification test slope 5.0° (8.75%); relaxed accessible ramp, stage ramp and building ramp 7.13°; curved parking ramp 7.97°; steep local road 9.09°; straight parking ramp 9.65°; local road with allowance about 10.2°; temporary site walkway up to 30°; stairs from about 26.6°.
- With the current 11.3° threshold, no code-compliant pedestrian ramp, parking ramp or road in Korea would be recognised as "stairs/ramp". With 8.5°, straight parking ramps built near the 17% limit (9.65°) and the steepest local or campus roads (9.1–10.2°) would qualify, while accessible ramps (4.76°, 7.13°) and curved parking ramps (7.97° or less) would still not.
- Between about 10° and 20° there is no codified permanent walking surface. A measured slope in that band is likely a non-compliant or old ramp, a landscaped embankment, a temporary walkway, or a short stair whose steps were smoothed by the map.
- An accessible ramp's legal side protection is a handrail at 0.8–0.9 m with nothing required below it, so a low robot body can leave the ramp sideways under the rail. The same holds for short ramps (under 1.8 m long and under 0.15 m high), which need no handrail at all.
- Ramp runs are short: at 1/12 a landing every 0.75 m of rise means runs of at most 9 m, each followed by a 1.5 m landing, which is shorter than the 1.6 m body.

### Gaps
- Current text of 교통약자법 시행규칙 별표 1 and of 보도 설치 및 관리 지침 was not retrieved. A 2018 MOLIT notice (공고 제2018-757호) proposed cross slope 1/50 as the rule with 1/25 as the exception and 유효폭 2.0 m (minimum 1.5 m); I could not open the page ([molit.go.kr](https://molit.go.kr/USR/I0204/m_45/dtl.jsp?idx=15594) redirected endlessly) or confirm the adopted text.
- The current 도로의 구조·시설 기준에 관한 규칙 제25조 table and the bicycle-path 종단경사 table (제9조) were not retrieved.
- The exact wording of the 3 m, 8.5% / 7% parking-ramp provision should be re-read in the official text; the summary I received was ambiguous about where the 3 m section lies.
- No rule on slopes of private campus roads or landscape paths was found; campuses are generally outside the road rules unless a permit condition applies.

## 3. Where an open drop of 0.3 m or more without railing, wall or curb can legally exist in Korea

### Takeaway
Korea has no general "guard above X mm" rule like the US 762 mm trigger. Height- or location-triggered guard duties were found only for stairs above 1 m, roofs and balconies from the 2nd floor up, and workplaces; everything else relies on general "risk of falling" wording. Drops of 0.3–1.0 m at stair sides, ramp sides, ground-level terraces and planters can therefore be legally unguarded, and loading-dock and stage edges are left open by design in every system reviewed.

### Cited Findings

- Stairs and landings: guard or wall required only above 1 m total height (피난방화규칙 제15조제1항제2호) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- Ramps replacing stairs inherit the same 1 m trigger (제15조제6항) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙)
- Balconies and roofs: the 1.2 m guard applies to 옥상광장 and to 노대등 on the 2nd floor or higher; a 노대등 that cannot be entered is exempt (건축법 시행령 제40조제1항) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축법-시행령)
- The "cannot be entered" exemption is contested in practice: a 2023 press report describes an apartment where a short barrier anyone could step over was used to omit the roof guard `[secondary; seen only as a search excerpt]` — [news.tf.co.kr](https://news.tf.co.kr/read/ogmeta/2017611.htm)
- Housing: 제18조 gives railing dimensions (120 / 90 cm, 10 cm openings) but, in the text retrieved, no height at which a railing becomes mandatory `[mirror]` — [nepla.ai](https://www.nepla.ai/law/주택건설기준-등에-관한-규정)
- Accessibility law, general duty: in 공공건물 및 공중이용시설, "장애인등이 추락할 우려가 있는 경우에는 난간 등 추락방지설비를 갖추어야 한다" (시행령 별표 2 제3호가목(12)(나)); no height threshold `[official PDF, read directly]` — [law.go.kr 별표 2](https://www.law.go.kr/LSW/flDownload.do?flSeq=140233133)
- Accessible ramp sides: the 5 cm curb or side wall is a recommendation; handrails start at 1.8 m length or 0.15 m height `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol)
- Stages: the law requires access by ramp or lift, not a guard on the stage edge; stage ramps may drop the handrail and keep only a 5 cm curb `[official PDF]` — [law.go.kr 별표 2](https://www.law.go.kr/LSW/flDownload.do?flSeq=140233133); `[secondary]` — [04noti.com](https://04noti.com/%EB%AC%B4%EB%8C%80-%EA%B2%BD%EC%82%AC%EB%A1%9C-%EC%9D%98%EB%AC%B4-%EC%A0%81%EC%9A%A9-%EB%8C%80%EC%83%81-%EB%B0%8F-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80%EC%A0%81%EC%9A%A9%EC%8B%9C%EC%A0%90-%EA%B8%B0/)
- One venue operator's own rule for temporary tiered seating: when the highest tier is 60 cm or more, the rear row needs a 1 m safety rail or an 85 cm safety wall. This is an institutional rule, not law `[secondary; seen only as a search excerpt]` — [theater.arko.or.kr](https://theater.arko.or.kr/Down/Rent/_Documents/%28별표%20제2호%29개축%20객석%20설치%20수칙.pdf)
- Workplaces, 산업안전보건기준에 관한 규칙 (현행 2026.03.02.) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/산업안전보건기준에-관한-규칙):
  - 제43조: ends of work platforms and passages and openings where a worker may fall need 안전난간, 울타리, 수직형 추락방망 or covers; no height threshold. Where a railing is very difficult to install or must be removed for the work, a fall-arrest net is required, and where that is also impractical, safety harnesses
  - 제13조 guard specification: top rail 90 cm or more above the floor, platform or ramp surface; one mid rail if the top rail is 120 cm or lower, otherwise two or more with gaps of 60 cm or less; 발끝막이판 10 cm or more; 2.7 cm pipe; 100 kg load
  - 제30조: open sides of stairs 1 m or higher need a guardrail
  - 제32조 and 제44조: harness and anchorage at fall risks of 2 m or more in height or depth
  - 제42조: work platform, net (at most 10 m below) or harness where workers may fall; platform edges and openings are handled by 제43조
  - 제20조: places with a fall risk are to be fenced off against entry by non-authorised workers
  - 제45조: roof edges need guardrails where there is a fall or slip risk; no height threshold
- A 2020 고용노동부 reply, as reported by a legal Q&A site, confirms that harnesses are the accepted substitute where a railing is hard to install under 제43조 `[secondary; seen only as a search excerpt]` — [albup.co.kr](https://albup.co.kr/page/interpretation_detail.php?com_idx=15135)
- Curbs: 25 cm or less on public roads (도로구조규칙 제16조) `[mirror]` — [nepla.ai](https://www.nepla.ai/law/도로의-구조ㆍ시설-기준에-관한-규칙); 10–15 cm inside parking ramps `[official]` — [law.go.kr](https://www.law.go.kr/lsLinkCommonInfo.do?lspttninfSeq=81561&chrClsCd=010202); 6–15 cm on accessible access routes `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol)
- Bicycle paths and roads: fall-prevention facilities at 낭떠러지 are required without numeric triggers `[mirror]` — [nepla.ai](https://www.nepla.ai/law/자전거-이용시설의-구조ㆍ시설-기준에-관한-규칙)
- Roadside vehicle barriers: a journal paper citing the 2012 차량방호안전시설 지침 says a roadside counts as a 절벽구간 when the slope is steeper than 1:1 (45°) and 4 m or higher. This is a criterion for vehicle barriers, not a pedestrian guard rule `[secondary; seen only as a search excerpt]` — [koreascience.kr](https://koreascience.kr/article/JAKO201312061569462.pdf)
- Multi-storey car parks: 추락방지 안전시설 are required from 2 floors up, aimed at vehicles `[official]` — [law.go.kr](https://www.law.go.kr/lsLinkCommonInfo.do?lspttninfSeq=81561&chrClsCd=010202)

### Inferences
- Likelihood ranking for negative-obstacle protection in Korean offices, universities and campuses, most to least frequent:
  1. Open sides of short stairs and their top landings up to 1.0 m (entrance steps, outdoor flights): explicitly legal, and the same trigger as the tested "open side of a stair flight".
  2. Sides of ramps: legal with a handrail only, or with nothing for very short ramps; the drop grows along the run, up to 0.75 m per run and more over several runs when the ramp is not a "ramp replacing stairs" above 1 m.
  3. Ground-floor raised terraces, podium decks, planters and retaining-wall tops: the 1.2 m guard rule starts at the 2nd floor, so a ground-level platform 0.5–1.2 m high (the tested case) is outside every height-triggered rule I found.
  4. Loading docks and service platforms: only the workplace rule applies, and it allows harness or net substitutes, so the working edge is normally open.
  5. Stage fronts and orchestra pits in auditoriums and lecture halls: no guard duty on the audience side.
  6. Curbs up to 0.25 m: below the 0.3 m threshold by rule, but stacked curb plus gutter or planter edges can exceed it.
- Korea's 1 m stair trigger is more permissive than the US building code (762 mm), UK guidance for non-dwellings (two or more risers, about 0.3 m) and EN ISO 14122-3 (500 mm). Unguarded drops of 0.3–1.0 m should therefore be expected more often in Korean buildings than a US- or UK-derived assumption suggests.
- Where a guard exists, only housing rules limit its openings (10 cm). Elsewhere a guard may be a top rail with one mid rail (workplace rule) or unspecified, so "a railing is present" does not guarantee a physical barrier at robot body height.

### Gaps
- I found no national rule that sets a guard trigger for raised exterior platforms, terraces, retaining walls (옹벽), planters or drainage channels. 조경설계기준 (KDS 34), 도시공원 관련 지침, local 건축조례 and 건축심의 기준 may contain such triggers; none could be opened.
- The pedestrian guard-fence (보행자용 방호울타리) provisions of 도로안전시설 설치 및 관리지침, including the often-quoted 110 cm height, could not be confirmed. A draft amendment of that guideline was reportedly on public notice 2026.7.10–7.31; contents unknown.
- No Korean rule or guideline on stage-edge or orchestra-pit protection was found in the text retrieved; 공연장 안전매뉴얼 and 객석 설계 안전 가이드 ([stagesafety.or.kr](https://stagesafety.or.kr/resource/venue/file/bo12.pdf)) exist but their numbers were not read.
- Rail-platform edge rules (screen doors, platform height) were not researched beyond noting that 교통약자법 별표 1 covers platforms ([easylaw.go.kr](https://www.easylaw.go.kr/CSA/template/hwp/csm/2860/3-1-1-2/parsed/content.view.html)).

## 4. International comparison in brief: IBC / ADA, OSHA, UK Approved Document K, EN ISO 14122

### Takeaway
The US building code requires guards above 762 mm but explicitly exempts loading docks and the audience side of stages; OSHA starts at 1.2 m with a loading-dock infeasibility exception and exempts stage and rail-platform perimeters outright; UK guidance asks for guarding from two risers (non-dwellings) or 600 mm (dwellings) but not where it obstructs loading bays. Unguarded dock and stage edges are thus a recognised, legal condition in all of these systems, not only in Korea.

### Cited Findings

**US building code (IBC)**

- Guards are required along open-sided walking surfaces (mezzanines, equipment platforms, aisles, stairs, ramps, landings) located more than 30 inches (762 mm) above the floor or grade below, measured at any point within 36 inches (914 mm) horizontally of the open edge. Text read from Washington State's IBC-based code, filing effective 2024-03-15 `[official state adoption]` — [WAC 51-50-1015](https://lawfilesext.leg.wa.gov/Law/WACArchive/2024/htm/WAC%20%2051%20-%2050%20%20CHAPTER/WAC%20%2051%20-%2050%20-1015.htm)
- Listed exceptions where guards are not required: the loading side of loading docks or piers; the audience side of stages and raised platforms, including stairs leading up to them; raised stage and platform floor areas such as runways, ramps and side stages; vertical openings in the performance area; elevated walking surfaces for stage lighting or equipment; vehicle service pits not accessible to the public; assembly seating at cross aisles; plus Washington additions for transit platforms and occupied roofs `[official state adoption]` — [WAC 51-50-1015](https://lawfilesext.leg.wa.gov/Law/WACArchive/2024/htm/WAC%20%2051%20-%2050%20%20CHAPTER/WAC%20%2051%20-%2050%20-1015.htm)
- 2021 IBC stair and guard numbers as summarised by an inspectors' association: width 44 in (1,118 mm), 36 in (914 mm) under 50 occupants; riser 4–7 in (102–178 mm); tread 11 in (279 mm) minimum (32.5° at 7/11); at most 12 ft (3.66 m) of rise between landings; landing depth equal to stair width, not required to exceed 48 in (1,219 mm) on a straight run; handrail 34–38 in (864–965 mm); guard height 42 in (1,067 mm); openings must stop a 4 in (102 mm) sphere `[secondary]` — [ccpia.org](https://ccpia.org/inspecting-stairways-railings-and-guards-at-commercial-buildings/)

**ADA Standards (2010), US Access Board**

- A ramp is any walking surface with running slope steeper than 1:20 (2.86°) `[official]` — [access-board.gov](https://www.access-board.gov/ada/)
- Section 405 `[official guide]` — [access-board.gov guide](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/): running slope 1:12 (4.76°) maximum; cross slope 1:48 (1.19°); clear width 36 in (914 mm); rise 30 in (762 mm) maximum per run; landings 60 in (1,524 mm) long; handrails on both sides when rise exceeds 6 in (152 mm)
- Existing sites with limited space: 1:10 (5.71°) for a rise up to 6 in (152 mm), 1:8 (7.13°) for a rise up to 3 in (76 mm) `[official guide]` — [access-board.gov guide](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/)
- Edge protection (405.9) is mandatory, by a curb at least 4 in (102 mm) high or a barrier that stops a 4 in sphere, or by extending the surface 12 in (305 mm) beyond the handrail; exempt are ramps of 6 in rise or less with side flares, landings serving an adjoining run or stair, and landing sides with a drop of 1/2 in (13 mm) or less within 10 in (254 mm) `[official guide]` — [access-board.gov guide](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/)
- Curb ramps (406): 1:12 running slope, side flares 1:10, counter slope 1:20, top landing 36 in (914 mm) `[official guide]` — [access-board.gov guide](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/)

**OSHA general industry (29 CFR 1910 Subpart D)**

- 1910.28(b)(1)(i): unprotected sides and edges 4 feet (1.2 m) or more above a lower level need a guardrail, net or personal fall protection `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.28(b)(1)(iii): on the working side of a platform used at a loading rack, loading dock or teeming platform, work may be done without fall protection if it is infeasible, the operation is in process, access is limited to authorised employees and they are trained `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.28(a)(2): the section does not apply to the exposed perimeters of entertainment stages or of rail-station platforms `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.28(b)(4): dockboards need guardrails or handrails at 4 ft (1.2 m), except for motorised material handling with falls not above 10 ft (3 m) and trained employees `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.28(b)(8): repair and service pits under 10 ft (3 m) deep need no fall protection if access within 6 ft (1.8 m) of the edge is limited and marked `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.28(b)(11): stairs with at least 3 treads and 4 risers need handrails and stair-rail systems on open sides; landings are guarded at 4 ft (1.2 m) `[official]` — [osha.gov 1910.28](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.28)
- 1910.29(b): guardrail top rail 42 in ± 3 in (107 cm ± 8 cm), midrail, openings 19 in (48 cm) or less, 200 lb (890 N) load; toeboards 3.5 in (9 cm) `[official]` — [osha.gov 1910.29](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.29)
- 1910.25: standard stairs at 30–50°, riser 9.5 in (24 cm) maximum, tread 9.5 in (24 cm) minimum, width 22 in (56 cm) minimum; landings at least the stair width and 30 in (76 cm) deep `[official]` — [osha.gov 1910.25](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.25)

**UK Approved Document K, 2013 edition (England)** `[official PDF, pages read directly]` — [gov.uk PDF](https://assets.publishing.service.gov.uk/media/60d5bdcde90e07716f516cfd/Approved_Document_K.pdf)

- Table 1.1 rise / going: private stair 150–220 mm / 220–300 mm with maximum pitch 42°; utility stair 150–190 mm / 250–400 mm; general access stair 150–170 mm / 250–400 mm (20.6–34.2°); 2R + G between 550 and 700 mm; preferred for schools: going 280 mm, rise 150 mm
- 1.34: handrail top 900–1,000 mm above pitch line or floor; both sides when the stair is 1,000 mm or wider
- 1.40: in buildings other than dwellings, guard the sides of flights and landings when there are two or more risers; 1.41: in dwellings, when the drop is more than 600 mm; 2.15: ramps are guarded the same way
- Ramps (Diagram 2.1): 1:20 (2.86°) for a 10 m going (500 mm rise), 1:15 (3.81°) for 5 m (333 mm), 1:12 (4.76°) for 2 m (166 mm); a floor of 1:20 or steeper is designed as a ramp
- 3.1: guarding where reasonably necessary at edges of floors, galleries, balconies, roofs, light wells and sunken areas, and in vehicle parks; not needed on ramps used only for vehicle access or "in places such as loading bays where it would obstruct normal use"
- Diagram 3.1 guard heights: 900 mm on flights and 1,100 mm elsewhere in residential, institutional, educational, office, public and retail buildings; factories and warehouses 900 mm on stairs and ramps, 1,100 mm at landings and floor edges; assembly buildings 800 mm within 530 mm in front of fixed seating; a 100 mm sphere must not pass where children under five may be present
- 4.3–4.4 loading bays: at least one exit point from the lower level, two stepped exit points or a refuge for bays of three or more vehicles; guarding where there is a danger of falling, or agreed alternative safeguards if guarding is not practical
- Diagram 4.2 vehicle barriers: at least 375 mm high at a floor or roof edge, 610 mm at a ramp edge

**EN ISO 14122 (permanent access to machinery)**

- EN ISO 14122-3:2016: a guard-rail is required when the height of fall exceeds 500 mm; minimum height 1,100 mm; not needed where a wall or machine surface within 180 mm acts as protection `[secondary: vendor summary]` — [axelent.com](https://axelent.com/safety-book/protecting-people/fall-protection)
- EN ISO 14122-1 (2001 text) pitch bands: ramp above 0° up to 20°, stair above 20° up to 45°, stepladder above 45° up to 75° `[search excerpt of the standard's definitions 3.2–3.4; pages not opened]` — [ISO 14122-1:2001 preview](https://cdn.standards.iteh.ai/samples/22590/af0ef8a149904200b6961712bf2850ec/ISO-14122-1-2001.pdf), [scribd.com copy](https://www.scribd.com/document/608361541/EN-ISO-14122-1-2001); a vendor blog adds that ramps should preferably not exceed 10° `[secondary; search excerpt]` — [item24 blog](https://blog.item24.com/?p=4019)

### Inferences
- Guard trigger heights side by side: UK non-dwellings about 0.3 m (two risers); EN ISO 14122-3 0.5 m; UK dwellings 0.6 m; IBC 0.762 m; Korea stairs 1.0 m; OSHA 1.2 m. Korea sits at the permissive end for stairs and has no trigger at all for ground-level platforms.
- The US and UK texts name loading docks and stage fronts as places where guards are waived. A robot design that treats these two as "always open edge" matches the regulatory intent everywhere.
- Landing depth is short everywhere: IBC caps the required depth at 1,219 mm on straight runs, OSHA allows 762 mm. A 1.6 m body exceeds legal landing depths in the US as well as in Korea.
- US accessible ramps always have physical edge protection (a 102 mm curb or equivalent); Korean ones need not. A cliff strategy tuned on US or ADA-style ramps will be over-optimistic in Korea.

### Gaps
- The ICC's own IBC text could not be opened (codes.iccsafe.org and UpCodes pages truncated before Section 1011); the 1015.2 wording comes from a state adoption and the stair numbers from a secondary checklist. The base IBC edition of the Washington text was not stated on the page.
- Approved Document K pages on ramp construction (kerb height on open sides), landing lengths and maximum risers per flight were not read. A search result reported a Building Safety Regulator call for evidence on Part K opened 2026-10-19; not verified.
- EN ISO 14122 numbers come from vendor summaries and an old edition excerpt, not the current standard text. Eurocode (EN 1991-1-1) only gives barrier loads and was not researched further.

## 5. Robot safety standards and Korean certification: stairs, steps, slopes, negative obstacles and falling

### Takeaway
No standard or certification scheme found prescribes a quantitative cliff or drop-detection test for an outdoor or service mobile robot. The Korean outdoor-robot certification tests a 5° slope and a 30 mm step and relies on "stay inside the operating zone"; ISO 13482 and the industrial mobile-robot standards treat falling as a hazard to be handled by risk assessment, stability and environment sensing; the only explicit "must not drop off an edge such as stairways" design requirement found is in the household vacuum-cleaner safety standard.

### Cited Findings

**Korea: 실외이동로봇 운행안전인증 (지능형 로봇 개발 및 보급 촉진법)**

- 지능형로봇법 version 시행 2025.10.01., 법률 제21065호 (타법개정; ministry renamed 산업통상부). 제2조제4호의2 defines 실외이동로봇 as an intelligent robot that can operate autonomously (including remote control) for delivery and similar purposes; 제40조의2 lets the minister certify operational safety for robots using sidewalks and designate 인증기관; 제40조의3 covers revocation; 제40조의4 requires insurance `[mirror]` — [nepla.ai](https://www.nepla.ai/law/지능형-로봇-개발-및-보급-촉진법)
- The scheme started on 2023-11-17; certified robots get pedestrian status under 도로교통법 and may use sidewalks, crosswalks and other pedestrian ways `[official press release, read directly]` — [산업통상자원부 보도자료 2023-11-16](https://www.motir.go.kr/attach/down/095a2dda9c864e1d90d751f7668a1117/9c5b4ef1c80d2a9d6887a42499181567)
- Eligibility: mass including load 500 kg or less; top speed 15 km/h or less (15 km/h up to 100 kg, 10 km/h for 100–230 kg, 5 km/h for 230–500 kg); width 800 mm or less, up to 1,200 mm where the sidewalk is at least 2,500 mm wide `[official press release]` — [산업통상자원부 보도자료](https://www.motir.go.kr/attach/down/095a2dda9c864e1d90d751f7668a1117/9c5b4ef1c80d2a9d6887a42499181567)
- The 16 test items: 1 질량 및 폭 제한; 2 운행 속도; 3 겉모양 (radius 3 mm or more); 4 동적 안정성: 경사로 주행 (5° 이상) / 단차 구조물 통과 (30 mm 이상); 5 비상정지; 6 운행구역 준수; 7 속도 제어 (±10%); 8 장애물 감지 (detect, then slow, stop or avoid); 9 알림음 (55–73 dB(A)); 10 등화장치 (surface 60°C or less); 11 방수 (IPX4 or better); 12 물리적 보안; 13 횡단보도 통행; 14 관제장치; 15 통신장애 대응; 16 원격조작 `[official press release]` — [산업통상자원부 보도자료](https://www.motir.go.kr/attach/down/095a2dda9c864e1d90d751f7668a1117/9c5b4ef1c80d2a9d6887a42499181567); same table in [경찰청·산업부 배포본](https://www.jipyong.com/uploads/editor/file/2025/02/231115.pdf)
- The certification label carries a declared "최대 등판각도" next to size, maximum load and maximum speed `[official press release, label image]` — [산업통상자원부 보도자료](https://www.motir.go.kr/attach/down/095a2dda9c864e1d90d751f7668a1117/9c5b4ef1c80d2a9d6887a42499181567)
- Detail of the criteria as reproduced by a legal wiki (dated 2024-08-13) `[secondary]` — [nepla.ai wiki](https://www.nepla.ai/wiki/it-정보-방송통신/로봇-드론/-일문일답-배달-목적으로-실외이동로봇을-제조하려고-하는데-어떤-사항을-준수해야-하나요-rv5n7zok8zm4):
  - Slope: drive from start to target on a track of 5° or more, crossing the target line within tolerance without the load shifting or falling; repeated in reverse if the robot can reverse
  - Step: pass a structure 30 mm or higher without overturning or losing the load, evaluated per KS B 7320 clause 5.3.2
  - Emergency stop: no risk of sliding or rolling on a slope
  - Speed control: within ±10% of the set speed on flat ground and on a slope of 5° or more, uphill and downhill
  - Obstacle detection per KS B 7320 clause 5.6; alert sound per clause 5.7
  - 운행구역 준수: keep to the designated zone and do not enter forbidden zones
  - Nothing on stairs, curbs, drop-offs or falling of the robot; "낙하" appears only for the load
- The criteria sit in 「실외이동로봇 운행안전인증 절차 및 기준 등에 관한 고시」 (criteria in its 별표 2–3), cited by a 2024 conference paper as 산업통상자원부 고시 제2023-123호 (2023-11-17); certified robots are checked every 2 years `[secondary and ministry page; both seen only as search excerpts]` — [koreascience.or.kr](https://koreascience.or.kr/article/CFKO202433161583351.pdf); [motir.go.kr 고시 안내](https://www.motir.go.kr/kor/article/ATCL0c554f816/64488/view)
- 한국로봇산업진흥원 was the candidate 인증기관 in November 2023 `[official press release]` — [산업통상자원부 보도자료](https://www.motir.go.kr/attach/down/095a2dda9c864e1d90d751f7668a1117/9c5b4ef1c80d2a9d6887a42499181567); in 2026 it runs a "실외이동로봇 기술지원사업" and Daegu subsidises 80% of the certification fee `[secondary; search excerpt]` — [dailian.co.kr](https://www.dailian.co.kr/news/view/1650000/%EB%A1%9C%EB%B4%87%EC%82%B0%EC%97%85%EC%A7%84%ED%9D%A5%EC%9B%90-%EC%8B%A4%EC%99%B8%EC%9D%B4%EB%8F%99%EB%A1%9C%EB%B4%87-%EA%B8%B0%EC%97%85-%EC%8B%9C%EC%9E%A5-2026)
- A 2026 government plan to enact a special act on safe use and commercialisation of mobile robots (operator registration, liability insurance, accident investigation) was reported; it is a plan, not law `[secondary; search excerpt, not opened]` — [kbmaeil.com](https://www.kbmaeil.com/article/20260531500390)

**ISO 13482:2014 (personal care robots: mobile servant, physical assistant, person carrier)**

- Table of contents `[official preview, read directly]` — [ISO 13482:2014 preview](https://cdn.standards.iteh.ai/samples/53820/5ddca453a6d141e5a558f4f791ea3229/ISO-13482-2014.pdf): 5.10 Hazards due to robot motion; 5.12 Hazards due to incorrect autonomous decisions and actions; 5.15 Hazardous environmental conditions; 5.16 Hazards due to localization and navigation errors; 6.3 Limits to operational spaces; 6.4 Safety-related speed control; 6.5 Safety-related environmental sensing; 6.6 Stability control
- Status: reviewed and confirmed in 2020, listed for revision; limited to earthbound robots `[official]` — [iso.org](https://www.iso.org/standard/53820.html)
- Companion ISO/TR 23482-1:2020 gives test methods, including a dynamic stability test for travel on inclined surfaces, steps and gaps with braking and acceleration, and a defined test travel surface (4.3) `[official catalogue listing, seen as search excerpt]` — [standards.iteh.ai](https://standards.iteh.ai/catalog/standards/iso/33e06e01-dcc8-4325-8b3c-8316152e2685/iso-tr-23482-1-2020)

**Industrial mobile robot standards**

- ISO 3691-4:2023 (2nd edition; the 2020 edition is withdrawn; a DIS for a 3rd edition is in enquiry) covers driverless industrial trucks; it states that the condition of the operating zone has a significant effect on safe operation and puts the zone preparation in Annex A; public zones and public roads are out of scope `[official]` — [iso.org](https://www.iso.org/standard/83545.html)
- Annex A works with zone types (hazard zone, restricted zone, and the added confined zone) and clearances such as 500 mm of side clearance for automatic restart `[secondary]` — [TÜV Rheinland whitepaper](https://www.tuv.com/content-media-files/master-content/services/industrial-services/pdf/tuv-rheinland-automated-guided-vehicle-whitepaper-2021.pdf)
- ANSI/A3 R15.08-1-2020 was reaffirmed as (R2026); Part 1 addresses the robot manufacturer, Part 2 (2023) integration, Part 3 the user `[secondary]` — [blog.ansi.org](https://blog.ansi.org/ansi/ansi-a3-r15-08-1-2020-r2026-mobile-robot-safety/)
- An A3 risk-assessment training deck lists "Negative Obstacles (cliff detection)": systems may need to detect drop-offs, and vehicles and loads shall not fall; no clause number is given `[secondary; search excerpt]` — [automate.org slides](https://www.automate.org/userAssets/a3/events/file/03%20-%20Robert%20Bollinger%20-%20Intro%20to%20Mobile%20Risk%20Assessment.pdf)
- ISO 25785-1 (safety requirements for dynamically stable industrial mobile robots, including legged robots) is still a committee draft `[official]` — [iso.org](https://www.iso.org/standard/91469.html); a trade article says it covers industrial environments where the public is excluded, points to ISO 13482 elsewhere, and is expected to assume level ground `[secondary]` — [i-scoop.eu](https://www.i-scoop.eu/iso-25785-1-explained-and-what-it-means-for-humanoid-robot-safety/)

**Public-area and delivery robots**

- ISO/TR 4448-1:2024 (public-area mobile robots, overview) is published; Part 2 (operational concepts) is a working draft and Part 3 is at project stage `[official]` — [iso.org Part 1](https://www.iso.org/standard/81068.html); [iso.org Part 2](https://www.iso.org/standard/89482.html)

**Floor-cleaning robots as a cliff-detection reference**

- IEC 60335-2-2 (vacuum cleaners), Amendment 1:2012 to the 2009 edition, clause 22.201: an automatic battery-powered cleaner shall have "a device to protect the appliance from dropping off the cleaning surface (e.g. stairways...)". A design requirement, not a quantified test `[official preview]` — [IEC 60335-2-2:2009/AMD1:2012 preview](https://cdn.standards.iteh.ai/samples/19717/66151c66fb494a9bba65e76aa81d7412/IEC-60335-2-2-2009-AMD1-2012.pdf)
- The 2019 (7th) edition replaced the 2009 edition and its amendments `[official]` — [webstore.iec.ch](https://webstore.iec.ch/publication/61319)
- IEC/ASTM 62885-7:2020 (dry-cleaning robots) is a performance-measurement method that states it is concerned with neither safety nor performance requirements; it includes mobility and autonomous-navigation tests `[official listing and preview; seen only as search excerpts]` — [webstore.iec.ch](https://webstore.iec.ch/publication/33895)
- IEC 62849:2016 (performance evaluation of mobile household robots) has a clause 9 "Managing a single step" `[official catalogue listing, seen as search excerpt]` — [standards.iteh.ai](https://standards.iteh.ai/catalog/standards/clc/2a94ce9d-e778-4e61-b863-f35f4bab69dc/en-62849-2016)
- IEC 63327:2021 covers automatic floor treatment machines for commercial use on top of IEC 60335-2-72; the 2026 draft revision excludes machines designed for slopes steeper than 20% (11.31°) and ties its safety functions to ISO 13849-1 / IEC 62061 `[official catalogue listing, seen as search excerpt]` — [prEN IEC 63327:2026](https://standards.iteh.ai/catalog/standards/clc/105a2a9c-8c54-448a-bbe6-8e9617686878/pren-iec-63327-2026); [IEC 63327:2021](https://webstore.iec.ch/en/publication/62787)

### Inferences
- For certification in Korea the robot must show slope and step capability (5°, 30 mm) but nothing about drop-offs; protection against falls is a design responsibility that the scheme only touches through "do not leave the designated zone". A team cannot point to a pass/fail number for cliff detection; it has to set its own.
- The Korean test slope (5°, 8.75%) is just above the accessible-ramp limit (4.76°), so the scheme assumes sidewalks and 1/12 ramps, not stairs or steep ramps. A stair-climbing quadruped operating on stairs is outside what the 16 items were written for.
- Width 0.62 m is inside the 800 mm limit; the published eligibility criteria mention no length limit, so the 1.6 m body is not excluded by the items I could read.
- The standards agree on a structure a team can adopt: (1) define the operating space and forbidden zones (ISO 13482 6.3, ISO 3691-4 Annex A, Korean item 6); (2) sense the environment and travel surface (ISO 13482 6.5); (3) keep stability on slopes, steps and gaps (ISO 13482 6.6, ISO/TR 23482-1); (4) treat localisation error as a hazard in its own right (ISO 13482 5.16), which matters because map-registered stairs and edges are only as safe as the localisation.
- The 20% (11.31°) limit in the draft commercial cleaning-robot standard coincides with the robot's current 11.3° threshold: "ordinary floor" in that product family ends exactly where this robot starts calling a slope "stairs/ramp".

### Gaps
- The 고시 itself and its 별표 could not be opened; the criteria come from the ministry's press release and a 2024 legal wiki. Whether the 고시 was amended in 2024–2026 is unknown. The title of KS B 7320 could not be confirmed.
- The text of ISO 13482 clauses 5.10, 5.16, 6.5 and 6.6 is paywalled. I could confirm the clause titles only; whether 6.5 names travel-surface or downward-step sensing explicitly was not confirmed.
- ISO 3691-4 Annex A and Annex B, the R15.08-1 and -2 clauses on negative obstacles, IEC 63327 and the current IEC 60335-2-2 edition were not readable; an 8th edition preview of IEC 60335-2-2 appears to exist ([webstore.ansi.org](https://webstore.ansi.org/preview-pages/IEC/preview_iec60335-2-2%7Bed8.0%7Den.pdf)) and was not checked.
- ISO 18646-1:2016 (locomotion performance tests for wheeled service robots, indoor) exists ([iso.org](https://www.iso.org/standard/63127.html)); its slope and sill test clauses could not be confirmed.
- I found no standard with a cliff test for legged robots, and no published count of robots certified under the Korean scheme.
- I found no reliable sources on what UL 3300 requires regarding stairs or drop-offs.

## 6. Typical real-world dimensions: docks, curbs, stages, stair widths

### Takeaway
Reliable numbers exist for curbs (up to 0.25 m in Korea) and for North American loading docks (1.2–1.3 m, up to 1.4 m); Korean stair widths follow directly from the code minimums (1.5 m schools, 1.2 m offices and universities). I found no authoritative Korean figure for loading-dock or stage height.

### Cited Findings
- Loading docks: the most common dock height is 48–52 inches (120–130 cm), with heights up to 55 inches (140 cm), in North America `[secondary]` — [Wikipedia: Loading dock](https://en.wikipedia.org/wiki/Loading_dock)
- Curbs in Korea: 25 cm or less along carriageways `[mirror]` — [nepla.ai](https://www.nepla.ai/law/도로의-구조ㆍ시설-기준에-관한-규칙); 16 cm or less in the BF certification manual `[secondary]` — [koreascience.kr](https://koreascience.kr/article/JAKO201515964636019.pdf); 6–15 cm on accessible access routes `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol); 10–15 cm in parking ramps `[official]` — [law.go.kr](https://www.law.go.kr/lsLinkCommonInfo.do?lspttninfSeq=81561&chrClsCd=010202)
- Small level changes on accessible routes: 2 cm or less in Korea `[secondary copy of the 별표]` — [nepla.ai wiki](https://www.nepla.ai/wiki/복지와-건강/사회복지/-유권해석-장애인-노인-임산부-등의-편의증진-보장에-관한-법률-시행규칙-별표-1-편의시설의-구조·재질등에-관한-세부기준-제2조제1항관련-1509xgx0mnol)
- Stair clear widths in Korea: 150 cm in 초등학교 and 중·고등학교; 120 cm in assembly and sales buildings and in other buildings above the 200 m² floor-area trigger (offices, universities); 60 cm for other stairs `[mirror]` — [nepla.ai](https://www.nepla.ai/law/건축물의-피난ㆍ방화구조-등의-기준에-관한-규칙); 120 cm common stairs and 90 cm outdoor stairs in housing `[secondary]` — [04noti.com](https://04noti.com/%EA%B3%84%EB%8B%A8-%EC%84%B8%EB%B6%80-%EC%84%A4%EC%B9%98%EA%B8%B0%EC%A4%80-%EB%8B%A8%EB%84%88%EB%B9%84-%EB%8B%A8%EB%86%92%EC%9D%B4-%EA%B3%84%EB%8B%A8%EB%84%88%EB%B9%84/); 1 m in workplaces `[mirror]` — [nepla.ai](https://www.nepla.ai/law/산업안전보건기준에-관한-규칙)
- Sidewalk widths: the national pedestrian-improvement index grades 유효보도폭 as A at 2.0 m or more, B 1.75 m, C 1.5 m, D 1.25 m, E 1.0 m and F under 1.0 m (보행교통 개선지표 수립 지침 별표 5, 개정 2025.12.08.), which shows that sidewalks narrower than 1.5 m are an expected condition `[official PDF, read directly]` — [law.go.kr](https://www.law.go.kr/LSW/flDownload.do?flSeq=159800413)
- Delivery robots in the Korean scheme are described as travelling at 4–5 km/h on average and being about 1 m tall `[official press release Q&A]` — [경찰청·산업부 배포본](https://www.jipyong.com/uploads/editor/file/2025/02/231115.pdf)
- Stage-related figure from UK guidance: an 800 mm guard is accepted within 530 mm in front of fixed seating in assembly buildings `[official]` — [gov.uk PDF](https://assets.publishing.service.gov.uk/media/60d5bdcde90e07716f516cfd/Approved_Document_K.pdf)

### Inferences
- The tested "platform edge 0.5–1.2 m without a guard" matches a loading dock (about 1.2–1.3 m by the North American figure) or a raised ground-floor terrace; both are legal in Korea without a guard under the rules found.
- A 0.3 m detection threshold sits just above the legal curb maximum (0.25 m), so it separates "curb" from "drop" cleanly on public roads; it will still trigger on two-riser steps (0.30–0.36 m), which are legal without any guard.
- On a 1.2 m wide flight the 0.62 m body leaves about 0.29 m of clearance per side when centred; on a 0.9 m outdoor housing stair about 0.14 m. Lateral localisation error has to stay well under those margins on open-sided flights.

### Gaps
- No Korean standard or guideline value for loading-dock (하역장, 도크) height was found; searches returned only truck-body dimensions from an open wiki, which I did not use.
- No Korean design value for stage height in school or university auditoriums was found.
- No dimension data for open drainage channels, planters or retaining walls on campuses was found.
- "Common" stair widths above are legal minimums; I found no survey of as-built stair widths in Korean offices or schools.

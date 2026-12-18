param([switch]$Check)
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    $shared = '../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto'
    $files = Get-ChildItem Controller/src, src, $shared -Filter '*.java' -Recurse
    if ($Check) { $files += Get-ChildItem checks -Filter '*.java' -Recurse }
    New-Item out -ItemType Directory -Force | Out-Null
    $files | ForEach-Object { '"' + $_.FullName.Replace('\','/') + '"' } | Set-Content sources.txt -Encoding ascii
    javac -encoding UTF-8 -cp 'lib/*' -d out '@sources.txt'
    if ($LASTEXITCODE) { throw 'Compilation failed' }
    $cp = 'lib/*;out;Controller/src'
    if ($Check) {
        java -cp $cp LogicCheck
        if ($LASTEXITCODE) { throw "Logic tests failed" }
        foreach ($scenario in 0,2) {
            $log = "scenario-$scenario.log"
            java "-Dflower.scenario=$scenario" -cp $cp virtual_robot.controller.Smoke | Tee-Object $log
            if ($LASTEXITCODE) { throw 'Simulator failed' }
            $trace = Get-Content $log -Raw
            if ($trace -notmatch 'Flower Run Parked at 1[34]\.\d+,11[23]\.' -or $trace -notmatch 'Parking shot') { throw 'Did not park' }
            if ($scenario -eq 0 -and ($trace -notmatch 'Curve into red parking' -or $trace -notmatch 'Hive deposits: [1-9]' -or
                    ([regex]::Matches($trace,'Pollen trip')).Count -ne 4)) { throw 'Collection failed' }
            if ($scenario -eq 2 -and ($trace -notmatch 'Park directly' -or $trace -match 'Hive shot|Pollen trip')) {
                throw 'Tag timeout failed'
            }
        }
    } else {
        java -cp $cp virtual_robot.controller.VirtualRobotApplication
    }
} finally { Pop-Location }

# 29/11/2026 : copies COMPLETES et autonomes (Pack and Go) des 2 robots, pour pouvoir revenir en arriere :
#   01_SolidWorks/KART (version a utiliser)          <- 5_PROPOSITION robot kart compact (a part)/Robot kart compact.SLDASM
#   01_SolidWorks/VERSION NORMALE (roue directrice)  <- 1_VERSION_FINALE (a ouvrir)/Assemblage1v2.SLDASM
# Pack and Go recopie l'assemblage et TOUTES ses pieces (visserie Toolbox comprise) et refait les liens vers les copies.
# Les dossiers d'origine ne sont pas modifies. Relancable (les dossiers cibles sont remplaces).
for ($i = 0; $i -lt 12 -and (Get-Process SLDWORKS -ErrorAction SilentlyContinue); $i++) { Start-Sleep -Seconds 10 }
if (Get-Process SLDWORKS -ErrorAction SilentlyContinue) { 'SolidWorks ouvert : abandon'; exit 1 }
$racine = (Resolve-Path (Join-Path ([Environment]::GetFolderPath('Desktop')) '*\01_SolidWorks')).Path
$kartSrc = Join-Path $racine '5_PROPOSITION robot kart compact (a part)'
$finSrc = Join-Path $racine '1_VERSION_FINALE (a ouvrir)'
$kart = Join-Path $racine 'KART (version a utiliser)'
$norm = Join-Path $racine 'VERSION NORMALE (roue directrice)'
foreach ($d in $kart, $norm) { if (Test-Path $d) { Remove-Item -Recurse -Force $d }; New-Item -ItemType Directory $d | Out-Null }
$dll = 'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist\'
[void][Reflection.Assembly]::LoadFrom($dll + 'SolidWorks.Interop.sldworks.dll')
[void][Reflection.Assembly]::LoadFrom($dll + 'SolidWorks.Interop.swconst.dll')
Add-Type -ReferencedAssemblies ($dll + 'SolidWorks.Interop.sldworks.dll'), ($dll + 'SolidWorks.Interop.swconst.dll') -TypeDefinition @'
using System;
using System.IO;
using System.Linq;
using System.Text;
using SolidWorks.Interop.sldworks;
public static class Copie {
    public static string Lancer(string[] sources, string[] cibles) {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = false; var j = new StringBuilder();
        try {
            for (int k = 0; k < sources.Length; k++) {
                int e = 0, w = 0;
                sw.CloseAllDocuments(true);
                var doc = (ModelDoc2)sw.OpenDoc6(sources[k], 2, 1, "", ref e, ref w);
                if (doc == null) { j.Append("ECHEC ouverture " + sources[k] + " err " + e + "\n"); continue; }
                var pg = (PackAndGo)doc.Extension.GetPackAndGo();
                pg.IncludeDrawings = false; pg.IncludeSimulationResults = false; pg.IncludeToolboxComponents = true; pg.IncludeSuppressed = true;
                object o; pg.GetDocumentNames(out o);
                var noms = ((object[])o).Cast<string>().ToArray();
                var doublons = noms.GroupBy(n => Path.GetFileName(n).ToLowerInvariant()).Where(g => g.Count() > 1).Select(g => g.Key).ToArray();
                pg.FlattenToSingleFolder = doublons.Length == 0;
                pg.SetSaveToName(true, cibles[k]);
                var st = (int[])doc.Extension.SavePackAndGo(pg);
                int ok = st == null ? 0 : st.Count(s => s == 0);
                j.AppendFormat("{0}\n  -> {1}\n  {2} fichiers, {3} copies sans erreur, dossier unique {4}{5}\n", sources[k], cibles[k], noms.Length, ok,
                    pg.FlattenToSingleFolder, doublons.Length > 0 ? " (noms en double : " + string.Join(", ", doublons) + ")" : "");
                if (st != null) for (int i = 0; i < st.Length; i++) if (st[i] != 0) j.AppendFormat("  statut {0} : {1}\n", st[i], noms[i]);
                sw.CloseAllDocuments(true);
                // controle : la copie s'ouvre-t-elle en ne prenant QUE des fichiers du dossier cible ?
                var copie = Directory.GetFiles(cibles[k], Path.GetFileName(sources[k]), SearchOption.AllDirectories).FirstOrDefault();
                if (copie != null) {
                    var d2 = (ModelDoc2)sw.OpenDoc6(copie, 2, 1, "", ref e, ref w);
                    object dep = ((ModelDoc2)d2).GetDependencies2(true, true, false);
                    var liste = ((object[])dep).Cast<string>().Where((s, i) => i % 2 == 1).ToArray();
                    int dehors = liste.Count(p => !p.StartsWith(cibles[k], StringComparison.OrdinalIgnoreCase));
                    j.AppendFormat("  controle de la copie : {0} pieces referencees, {1} en dehors du dossier{2}\n", liste.Length, dehors,
                        dehors > 0 ? " : " + string.Join(" | ", liste.Where(p => !p.StartsWith(cibles[k], StringComparison.OrdinalIgnoreCase)).Take(5)) : "");
                    sw.CloseAllDocuments(true);
                }
            }
        } catch (Exception ex) { j.Append("EXCEPTION " + ex.Message + "\n" + ex.StackTrace); }
        finally { sw.CloseAllDocuments(true); sw.ExitApp(); }
        return j.ToString();
    }
}
'@
$r = [Copie]::Lancer(@((Join-Path $kartSrc 'Robot kart compact.SLDASM'), (Join-Path $finSrc 'Assemblage1v2.SLDASM')), @($kart, $norm))
# fichiers d'accompagnement (pas des pieces SolidWorks)
Get-ChildItem $kartSrc -File | Where-Object { $_.Extension -in '.txt', '.png', '.log', '.step', '.stl' } | Copy-Item -Destination $kart
Copy-Item -Recurse (Join-Path $finSrc 'Documents') (Join-Path $norm 'Documents')
$r | Out-File "$PSScriptRoot\dupliquer_kart_normale.txt" -Encoding utf8
Get-Content "$PSScriptRoot\dupliquer_kart_normale.txt"

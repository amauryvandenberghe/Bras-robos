# 05/12/2026 : verification des dossiers SolidWorks VERSION FINALE (apres leur renommage).
# Pour chaque assemblage principal : ouverture, liste de TOUS les composants (sous-assemblages compris), chacun doit venir du
# dossier de l'assemblage (dossier autonome) et exister ; contraintes en erreur ; puis enregistrement (les chemins enregistres
# dans l'assemblage sont mis a jour vers le nouveau dossier). Sortie : verifier_dossiers_sw.txt a cote de ce script.
# Usage : SolidWorks FERME, powershell -ExecutionPolicy Bypass -File verifier_dossiers_sw.ps1
if (Get-Process SLDWORKS -ErrorAction SilentlyContinue) { 'SolidWorks ouvert : abandon'; exit 1 }
$racine = (Resolve-Path (Join-Path ([Environment]::GetFolderPath('Desktop')) '*\01_SolidWorks VERSION FINALE')).Path
$liste = @(
  (Join-Path $racine 'VERSION NORMALE (roue directrice)\Bras 50cm.SLDASM'),
  (Join-Path $racine 'VERSION NORMALE (roue directrice)\Assemblage1v2.SLDASM'),
  (Join-Path $racine 'KART\Bras 50cm.SLDASM'),
  (Join-Path $racine 'KART\Robot kart compact.SLDASM'))
$dll = 'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist\'
[void][Reflection.Assembly]::LoadFrom($dll + 'SolidWorks.Interop.sldworks.dll')
[void][Reflection.Assembly]::LoadFrom($dll + 'SolidWorks.Interop.swconst.dll')
$cs = @'
using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
public static class Verif {
    public static string Lancer(string[] liste) {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = false; var j = new StringBuilder();
        try {
            foreach (var a in liste) {
                int e = 0, w = 0;
                sw.CloseAllDocuments(true);   // KART et VERSION NORMALE ont des fichiers de meme nom : jamais les deux en memoire
                string dossier = Path.GetDirectoryName(a);
                var doc = (ModelDoc2)sw.OpenDoc6(a, 2, 1 | 256, "", ref e, ref w);   // silencieux, charge
                if (doc == null) { j.Append(a + " : OUVERTURE IMPOSSIBLE (erreur " + e + ")\n"); continue; }
                doc.ForceRebuild3(false);
                var comps = ((object[])((AssemblyDoc)doc).GetComponents(false) ?? new object[0]).Cast<Component2>().ToArray();
                int dehors = 0, absents = 0, supprimes = 0, toolbox = 0, internes = 0; var pb = new List<string>();
                foreach (var c in comps) {
                    string p = c.GetPathName();
                    bool ici = p.StartsWith(dossier + "\\", StringComparison.OrdinalIgnoreCase);
                    bool existe = File.Exists(p);
                    bool sup = c.IsSuppressed();
                    bool tb = p.IndexOf("SOLIDWORKS Data", StringComparison.OrdinalIgnoreCase) >= 0;   // vis de la bibliotheque Toolbox
                    bool interne = c.IsVirtual || p.Contains("~~");                                    // composant enregistre DANS le fichier parent
                    if (!ici) { dehors++; if (tb) toolbox++; else if (interne) internes++; }
                    if (!existe && !interne) absents++;
                    if (sup) supprimes++;
                    if (((!ici && !tb && !interne) || (!existe && !interne)) && pb.Count < 60) pb.Add("    " + c.Name2 + " -> " + p + (existe ? "" : " (ABSENT)"));
                }
                int nb = 0, nbErr = 0;
                for (var ft = (Feature)doc.FirstFeature(); ft != null; ft = (Feature)ft.GetNextFeature()) {
                    if (ft.GetTypeName2() != "MateGroup") continue;
                    for (var m = (Feature)ft.GetFirstSubFeature(); m != null; m = (Feature)m.GetNextSubFeature()) {
                        bool avert; int code = m.GetErrorCode2(out avert); nb++; if (code != 0) nbErr++;
                    }
                }
                bool ok = (System.Environment.GetEnvironmentVariable("SW_ENREGISTRER") == "1") ? doc.Save3(1, ref e, ref w) : false;  // 05/12 : deja enregistres au 1er passage
                j.Append(Path.GetFileName(dossier) + " / " + Path.GetFileName(a) + " : " + comps.Length + " composants, " + dehors +
                         " hors du dossier (dont " + toolbox + " vis Toolbox et " + internes + " internes), " + absents + " fichiers absents, " + supprimes + " supprimes ; " + nb + " contraintes, " +
                         nbErr + " en erreur ; avertissements ouverture " + w + " ; enregistre " + ok + "\n");
                foreach (var s in pb) j.Append(s + "\n");
            }
        } catch (Exception ex) { j.Append("EXCEPTION " + ex.Message + "\n" + ex.StackTrace); }
        finally { sw.CloseAllDocuments(true); sw.ExitApp(); }
        return j.ToString();
    }
}
'@
Add-Type -ReferencedAssemblies ($dll + 'SolidWorks.Interop.sldworks.dll'), ($dll + 'SolidWorks.Interop.swconst.dll') -TypeDefinition $cs
[Verif]::Lancer($liste) | Out-File "$PSScriptRoot\verifier_dossiers_sw.txt" -Encoding utf8
Get-Content "$PSScriptRoot\verifier_dossiers_sw.txt"

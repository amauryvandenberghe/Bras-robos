# 03/12/2026 : machoires ENTONNOIR (validees par l'utilisateur) dans SolidWorks, SANS refaire l'assemblage du bras.
# 04/12/2026 : reutilise tel quel pour les machoires COQUILLE RELEVEES (cao_bras.py, _machoire_plan_coquille) : il prend
# n'importe quelles machoire_a/b.step du meme repere.
# Dans machoire_a.SLDPRT et machoire_b.SLDPRT (dossiers KART et VERSION NORMALE) : le corps importe (ancien berceau
# spherique) est supprime et remplace par le corps du nouveau STEP (meme repere). Les esquisses d'axe ("Axe_propre")
# restent : les contraintes de pivot de "Bras 50cm.SLDASM" ne bougent pas. Puis l'assemblage du bras est reconstruit
# et ses contraintes en erreur comptees. STEP : bras_50cm/pieces/machoire_a/b.step (cao_bras.py), copies dans $steps.
# Usage : SolidWorks FERME, powershell -ExecutionPolicy Bypass -File machoires_entonnoir_sw.ps1 <dossier des STEP>
param([string]$steps)
if (Get-Process SLDWORKS -ErrorAction SilentlyContinue) { 'SolidWorks ouvert : abandon'; exit 1 }
$racine = (Resolve-Path (Join-Path ([Environment]::GetFolderPath('Desktop')) '*\01_SolidWorks VERSION FINALE')).Path   # 05/12 : dossiers renommes
$dossiers = @((Join-Path $racine 'KART'), (Join-Path $racine 'VERSION NORMALE (roue directrice)'))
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
public static class Machoires {
    static double Volume(ModelDoc2 d) { var m = (MassProperty)d.Extension.CreateMassProperty(); return m == null ? -1 : m.Volume * 1e6; }
    public static string Lancer(string[] dossiers, string steps) {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = false; var j = new StringBuilder();
        try {
            int e = 0, w = 0, err = 0;
            sw.CloseAllDocuments(true);
            foreach (var nom in new[] { "machoire_a", "machoire_b" }) {
                string st = Path.Combine(Path.GetTempPath(), nom + "_entonnoir_import.step");   // autre nom : sinon conflit avec la piece
                File.Copy(Path.Combine(steps, nom + ".step"), st, true);
                var imp = (ModelDoc2)sw.LoadFile4(st, "r", sw.GetImportFileData(st), ref err);
                if (imp == null) { j.Append(nom + " : import STEP impossible " + err + "\n"); continue; }
                var corps = ((object[])((PartDoc)imp).GetBodies2((int)swBodyType_e.swSolidBody, true)).Cast<Body2>().ToArray();
                j.Append(nom + " : STEP " + corps.Length + " corps, " + Volume(imp).ToString("F2") + " cm3\n");
                foreach (var dossier in dossiers) {
                    string f = Path.Combine(dossier, nom + ".SLDPRT");
                    if (!File.Exists(f)) { j.Append("  absent : " + f + "\n"); continue; }
                    var doc = (ModelDoc2)sw.OpenDoc6(f, 1, 1, "", ref e, ref w);
                    if (doc == null) { j.Append("  ouverture impossible : " + f + "\n"); continue; }
                    double v0 = Volume(doc);
                    var types = new List<string>(); var aSuppr = new List<Feature>();
                    for (var ft = (Feature)doc.FirstFeature(); ft != null; ft = (Feature)ft.GetNextFeature()) {
                        types.Add(ft.Name + ":" + ft.GetTypeName2());
                        // tout ce qui n'est ni un dossier, ni un plan, ni l'origine, ni une esquisse 3D = ancien corps
                        // (BaseBody de l'import STEP, ou corps ajoute par un passage precedent de ce script)
                        var t = ft.GetTypeName2();
                        if (!t.EndsWith("Folder") && t != "DetailCabinet" && t != "RefPlane" && t != "OriginProfileFeature" && t != "3DProfileFeature") aSuppr.Add(ft);
                    }
                    doc.ClearSelection2(true);
                    foreach (var ft in aSuppr) ft.Select2(true, 0);
                    bool sup = aSuppr.Count > 0 && doc.Extension.DeleteSelection2(0);
                    int n = 0;
                    foreach (var b in corps) if (((PartDoc)doc).CreateFeatureFromBody3((Body2)b.Copy(), false, 0) != null) n++;
                    doc.ForceRebuild3(false);
                    double v1 = Volume(doc);
                    bool axe = ((PartDoc)doc).FeatureByName("Axe_propre") != null;
                    bool ok = doc.Save3(1, ref e, ref w);
                    j.Append("  " + Path.GetFileName(dossier) + " : supprime " + aSuppr.Count + " (" + sup + "), ajoute " + n +
                             " corps, volume " + v0.ToString("F2") + " -> " + v1.ToString("F2") + " cm3, Axe_propre " + axe +
                             ", enregistre " + ok + "\n    fonctions avant : " + string.Join(", ", types) + "\n");
                    sw.CloseDoc(doc.GetTitle());
                }
                sw.CloseDoc(imp.GetTitle());
            }
            foreach (var dossier in dossiers) {
                string a = Path.Combine(dossier, "Bras 50cm.SLDASM");
                if (!File.Exists(a)) { j.Append("absent : " + a + "\n"); continue; }
                var doc = (ModelDoc2)sw.OpenDoc6(a, 2, 1, "", ref e, ref w);
                doc.ForceRebuild3(false);
                int nb = 0, nbErr = 0; var mauvaises = new List<string>();
                for (var ft = (Feature)doc.FirstFeature(); ft != null; ft = (Feature)ft.GetNextFeature()) {
                    if (ft.GetTypeName2() != "MateGroup") continue;
                    for (var m = (Feature)ft.GetFirstSubFeature(); m != null; m = (Feature)m.GetNextSubFeature()) {
                        bool avert; int code = m.GetErrorCode2(out avert); nb++;
                        if (code != 0) { nbErr++; mauvaises.Add(m.Name + " (" + code + (avert ? ", avertissement" : "") + ")"); }
                    }
                }
                bool ok = doc.Save3(1, ref e, ref w);
                doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
                doc.Extension.SaveAs(Path.Combine(dossier, "Bras 50cm.png"), 0, 1, null, ref e, ref w);
                j.Append(Path.GetFileName(dossier) + " / Bras 50cm : " + nb + " contraintes, " + nbErr + " en erreur, enregistre " + ok + "\n");
                foreach (var s in mauvaises) j.Append("    " + s + "\n");
                sw.CloseDoc(doc.GetTitle());
            }
        } catch (Exception ex) { j.Append("EXCEPTION " + ex.Message + "\n" + ex.StackTrace); }
        finally { sw.CloseAllDocuments(true); sw.ExitApp(); }
        return j.ToString();
    }
}
'@
Add-Type -ReferencedAssemblies ($dll + 'SolidWorks.Interop.sldworks.dll'), ($dll + 'SolidWorks.Interop.swconst.dll') -TypeDefinition $cs
[Machoires]::Lancer($dossiers, $steps) | Out-File "$PSScriptRoot\machoires_entonnoir_sw.txt" -Encoding utf8
Get-Content "$PSScriptRoot\machoires_entonnoir_sw.txt"

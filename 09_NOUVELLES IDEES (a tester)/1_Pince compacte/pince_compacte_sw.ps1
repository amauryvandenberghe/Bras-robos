# 05/12/2026 : PINCE COMPACTE (proposition a tester) -> sous-assemblage SolidWorks "Pince compacte.SLDASM".
# Lit les STEP de pieces\ (ecrits par pince_compacte.py, tous dans le repere du lien "bras quatre", celui de l'ancien corps de
# pince), les convertit en pieces SolidWorks dans SolidWorks\, les insere a l'origine (deja en place les unes par rapport aux
# autres), les fixe, cherche les interferences et enregistre 3 vues PNG. La VERSION FINALE n'est ni lue ni modifiee.
# Usage : FERMER SolidWorks, puis dans PowerShell :  & ".\pince_compacte_sw.ps1"   (compte-rendu : pince_compacte_sw.txt)
for ($i = 0; $i -lt 12 -and (Get-Process SLDWORKS -ErrorAction SilentlyContinue); $i++) { Start-Sleep -Seconds 10 }
if (Get-Process SLDWORKS -ErrorAction SilentlyContinue) { 'SolidWorks ouvert : le fermer puis relancer ce script'; exit 1 }
$pieces = Join-Path $PSScriptRoot 'pieces'
$sortie = Join-Path $PSScriptRoot 'SolidWorks'
New-Item -ItemType Directory -Force $sortie | Out-Null
# nom du STEP dans pieces\  ->  nom de la piece SolidWorks (prefixe "PC" : la visserie de la version finale s'appelle deja
# "Vis M3x16", "Ecrou M3"... et SolidWorks confondrait deux fichiers de meme nom)
$table = [ordered]@{
    'pince_compacte_corps'           = 'PC corps (imprime)'
    'pince_compacte_machoire_servo'  = 'PC machoire sur le servo (imprimee)'
    'pince_compacte_machoire_libre'  = 'PC machoire libre (imprimee)'
    'MG90S_pince (modele)'           = 'PC MG90S (modele)'
    'palonnier_broche (modele)'      = 'PC palonnier broche (modele)'
    'vis M3x16'                      = 'PC vis M3x16 (axe machoire libre)'
    'rondelle M3'                    = 'PC rondelle M3'
    'ecrou M3'                       = 'PC ecrou M3'
    'vis 2x8 patte 1'                = 'PC vis 2x8 patte 1'
    'vis 2x8 patte 2'                = 'PC vis 2x8 patte 2'
}
$manque = @($table.Keys | Where-Object { -not (Test-Path -LiteralPath (Join-Path $pieces ($_ + '.step'))) })
if ($manque.Count) { 'STEP absents dans pieces\ (lancer d''abord : wsl bash cao.sh) : ' + ($manque -join ', '); exit 1 }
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
public static class PinceCompacte {
    static double[] Ident() { var d = new double[16]; d[0] = d[4] = d[8] = 1; d[12] = 1; return d; }
    static string Importer(SldWorks sw, string step, string sldprt, StringBuilder j) {
        int e = 0, w = 0, err = 0;
        if (File.Exists(sldprt)) File.Delete(sldprt);
        var imp = (ModelDoc2)sw.LoadFile4(step, "r", sw.GetImportFileData(step), ref err);
        if (imp == null) { j.Append("ECHEC import " + step + " err " + err + "\n"); return null; }
        imp.Extension.SaveAs(sldprt, 0, 1, null, ref e, ref w);
        sw.CloseDoc(imp.GetTitle());
        return sldprt;
    }
    public static string Lancer(string dossierPieces, string dossierSW, string[] steps, string[] noms) {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = false; var mu = (MathUtility)sw.GetMathUtility(); var j = new StringBuilder();
        int e = 0, w = 0, err = 0;
        try {
            var fichiers = new List<string>();
            for (int i = 0; i < steps.Length; i++) {
                var f = Importer(sw, Path.Combine(dossierPieces, steps[i] + ".step"), Path.Combine(dossierSW, noms[i] + ".SLDPRT"), j);
                if (f != null) fichiers.Add(f);
            }
            string modele = sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly);
            var doc = (ModelDoc2)sw.NewDocument(modele, 0, 0, 0);
            var ad = (AssemblyDoc)doc;
            foreach (var f in fichiers) {
                sw.OpenDoc6(f, 1, 1, "", ref e, ref w);
                sw.ActivateDoc3(doc.GetTitle(), false, 0, ref err);
                var c = ad.AddComponent5(f, 0, "", false, "", 0, 0, 0);
                if (c == null) { j.Append("ECHEC insertion " + f + "\n"); continue; }
                c.Transform2 = (MathTransform)mu.CreateTransform(Ident());     // deja en place : repere "bras quatre"
                doc.ClearSelection2(true); c.Select4(false, null, false); ad.FixComponent(); doc.ClearSelection2(true);
                var b = (double[])c.GetBox(false, false);
                j.AppendFormat("  {0,-45} boite x {1:F1}..{2:F1} y {3:F1}..{4:F1} z {5:F1}..{6:F1} mm\n", c.Name2, b[0] * 1000, b[3] * 1000, b[1] * 1000, b[4] * 1000, b[2] * 1000, b[5] * 1000);
            }
            doc.ForceRebuild3(false);
            var mgr = ad.InterferenceDetectionManager;
            mgr.TreatCoincidenceAsInterference = false; mgr.TreatSubAssembliesAsComponents = true; mgr.IncludeMultibodyPartInterferences = false; mgr.IgnoreHiddenBodies = true;
            var lst = mgr.GetInterferences() as object[];
            if (lst != null) foreach (IInterference it in lst) j.AppendFormat("  INTERFERENCE {0:F2} mm3 : {1}\n", it.Volume * 1e9, string.Join(" / ", ((object[])it.Components).Cast<Component2>().Select(c => c.Name2)));
            mgr.Done();
            j.Append("interferences : " + (lst == null ? 0 : lst.Length) + " (attendues : filets des vis 2x8 dans leurs avant-trous de 1,7 mm, vis dans les pattes du modele de servo)\n");
            string nom = Path.Combine(dossierSW, "Pince compacte.SLDASM");
            j.Append("enregistre : " + doc.Extension.SaveAs(nom, 0, 1, null, ref e, ref w) + " err " + e + "\n");
            foreach (var v in new[] { Tuple.Create(7, "vue isometrique"), Tuple.Create(1, "vue de face"), Tuple.Create(5, "vue de dessus") }) {
                doc.ShowNamedView2("", v.Item1); doc.ViewZoomtofit2();
                doc.Extension.SaveAs(Path.Combine(dossierSW, "Pince compacte (" + v.Item2 + ").png"), 0, 1, null, ref e, ref w);
            }
        } catch (Exception ex) { j.Append("EXCEPTION " + ex.Message + "\n" + ex.StackTrace); }
        finally { sw.CloseAllDocuments(true); sw.ExitApp(); }
        return j.ToString();
    }
}
'@
Add-Type -ReferencedAssemblies ($dll + 'SolidWorks.Interop.sldworks.dll'), ($dll + 'SolidWorks.Interop.swconst.dll') -TypeDefinition $cs
[PinceCompacte]::Lancer($pieces, $sortie, [string[]]@($table.Keys), [string[]]@($table.Values)) | Out-File (Join-Path $PSScriptRoot 'pince_compacte_sw.txt') -Encoding utf8
Get-Content (Join-Path $PSScriptRoot 'pince_compacte_sw.txt')

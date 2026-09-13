#!/usr/bin/env python3
"""hss_bolge_duzenleyici
------------------------
HSS bolgelerini (hss_bolgeleri.json) elle JSON duzenlemeden yonetmek icin
SADE bir masaustu arayuz.

NEDEN TKINTER: Python'un kendi standart kutuphanesinde geliyor -- yeni bir
bagimlilik eklemez (bkz. CLAUDE.md #37: "zaten mevcut mu?"). Harita/tiklama
tabanli bir arac degil, kasitli olarak FORM + LISTE tabanli: yarisma
gunu elindeki bilgi zaten kesin lat/lon/yaricap degerleri oluyor
("haritada su civarda" degil), o yuzden en guvenilir giris yontemi
dogrudan sayi girmek. En sik ihtiyac duyulacak islem -- bir HSS'yi anlik
aktif/pasif yapmak -- tek tusla yapiliyor.

NASIL CALISIR
-------------
hss_kacinma_node.py'nin okudugu AYNI hss_bolgeleri.json dosyasini
duzenler. Dugum bu dosyayi CALISIRKEN periyodik olarak yeniden okudugu
icin (bkz. o dugumdeki `_bolge_yenileme_tick`), buradan kaydedilen bir
degisiklik saniyeler icinde kendiliginden etkili olur -- dugumu yeniden
baslatmaya gerek yoktur. Yazim atomik (bkz. hss_bolge.bolge_dosyasi_yaz),
yani dugum asla yarim bir dosya okumaz.

Kullanim:
    ros2 run hss_kacinma hss_bolge_duzenleyici
    ros2 run hss_kacinma hss_bolge_duzenleyici --dosya /baska/yol/bolgeler.json
"""

import argparse
import json
import os
import tkinter as tk
from tkinter import messagebox, ttk

from hss_kacinma.hss_bolge import bolge_dosyasi_yaz


def _varsayilan_dosya_yolu():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('hss_kacinma'), 'config', 'hss_bolgeleri.json')
    except Exception:
        return ''


class HssBolgeDuzenleyici(tk.Tk):

    def __init__(self, dosya_yolu):
        super().__init__()
        self.title('HSS Bolge Duzenleyici')
        self.geometry('620x420')
        self.dosya_yolu = dosya_yolu
        self.veri = {'bolgeler': []}
        self.secili_index = None
        self.kirli = False

        self._arayuzu_kur()
        self._dosyadan_yukle()

    # ---------- arayuz ----------

    def _arayuzu_kur(self):
        ana = ttk.Frame(self, padding=10)
        ana.pack(fill='both', expand=True)

        sol = ttk.Frame(ana)
        sol.pack(side='left', fill='both', expand=True, padx=(0, 10))

        ttk.Label(sol, text='HSS Bolgeleri', font=('', 11, 'bold')).pack(anchor='w')
        self.liste = tk.Listbox(sol, font=('Courier', 10))
        self.liste.pack(fill='both', expand=True, pady=(4, 4))
        self.liste.bind('<<ListboxSelect>>', self._secim_degisti)

        liste_dugmeler = ttk.Frame(sol)
        liste_dugmeler.pack(fill='x')
        ttk.Button(liste_dugmeler, text='Aktif/Pasif', command=self._aktif_pasif_degistir).pack(side='left')
        ttk.Button(liste_dugmeler, text='Sil', command=self._sil).pack(side='left', padx=4)

        sag = ttk.Frame(ana, width=260)
        sag.pack(side='right', fill='y')

        ttk.Label(sag, text='Bolge bilgisi', font=('', 11, 'bold')).grid(
            row=0, column=0, columnspan=2, sticky='w', pady=(0, 8))

        self._alanlar = {}
        etiketler = [
            ('isim', 'Isim'),
            ('merkez_lat', 'Merkez enlem'),
            ('merkez_lon', 'Merkez boylam'),
            ('yaricap_m', 'Yaricap (m)'),
            ('guvenlik_payi_m', 'Guvenlik payi (m)'),
        ]
        for i, (anahtar, etiket) in enumerate(etiketler, start=1):
            ttk.Label(sag, text=etiket + ':').grid(row=i, column=0, sticky='w', pady=3)
            giris = ttk.Entry(sag, width=18)
            giris.grid(row=i, column=1, sticky='ew', pady=3)
            self._alanlar[anahtar] = giris

        self._aktif_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(sag, text='Aktif', variable=self._aktif_var).grid(
            row=len(etiketler) + 1, column=0, columnspan=2, sticky='w', pady=(4, 10))

        ttk.Button(sag, text='Yeni Ekle', command=self._ekle).grid(
            row=len(etiketler) + 2, column=0, columnspan=2, sticky='ew', pady=2)
        ttk.Button(sag, text='Seciliyi Guncelle', command=self._guncelle).grid(
            row=len(etiketler) + 3, column=0, columnspan=2, sticky='ew', pady=2)

        ttk.Separator(sag, orient='horizontal').grid(
            row=len(etiketler) + 4, column=0, columnspan=2, sticky='ew', pady=10)

        ttk.Button(sag, text='Diskten Yeniden Yukle', command=self._dosyadan_yukle).grid(
            row=len(etiketler) + 5, column=0, columnspan=2, sticky='ew', pady=2)
        ttk.Button(sag, text='Kaydet', command=self._kaydet).grid(
            row=len(etiketler) + 6, column=0, columnspan=2, sticky='ew', pady=2)

        self.durum_etiketi = ttk.Label(self, text='', anchor='w', padding=(10, 4))
        self.durum_etiketi.pack(fill='x', side='bottom')

    # ---------- dosya G/Ç ----------

    def _dosyadan_yukle(self):
        if not self.dosya_yolu:
            messagebox.showerror(
                'Dosya yolu yok',
                'Bolge dosyasi otomatik bulunamadi. --dosya ile acikca belirt.')
            return
        if os.path.exists(self.dosya_yolu):
            try:
                with open(self.dosya_yolu) as f:
                    self.veri = json.load(f)
            except (json.JSONDecodeError, OSError) as e:
                messagebox.showerror('Okuma hatasi', f'{self.dosya_yolu} okunamadi:\n{e}')
                return
        else:
            self.veri = {'bolgeler': []}
        self.veri.setdefault('bolgeler', [])
        self.kirli = False
        self._listeyi_tazele()
        self._durum(f'Yuklendi: {self.dosya_yolu} ({len(self.veri["bolgeler"])} bolge)')

    def _kaydet(self):
        if not self.dosya_yolu:
            messagebox.showerror('Dosya yolu yok', 'Kaydedilecek dosya yolu bilinmiyor.')
            return
        try:
            # Atomik yazim: hss_kacinma_node dosyayi calisirken yeniden
            # okuyor, yarim bir dosya ona "hic bolge yok" gibi gorunur.
            bolge_dosyasi_yaz(self.dosya_yolu, self.veri)
        except OSError as e:
            messagebox.showerror('Kaydetme hatasi', f'{self.dosya_yolu} yazilamadi:\n{e}')
            return
        self.kirli = False
        self._durum(
            f'Kaydedildi: {self.dosya_yolu}  |  '
            f'Calisan bir hss_kacinma_node varsa degisikligi kendiliginden '
            f'yeniden yukler (yeniden baslatma gerekmez).')

    # ---------- liste <-> form ----------

    def _listeyi_tazele(self):
        self.liste.delete(0, tk.END)
        for b in self.veri['bolgeler']:
            durum = 'AKTIF' if b.get('aktif', True) else 'pasif'
            self.liste.insert(
                tk.END,
                f"{b['isim']:<12} {b['merkez_lat']:.6f},{b['merkez_lon']:.6f}  "
                f"r={b['yaricap_m']:.0f}+{b.get('guvenlik_payi_m', 0.0):.0f}m  [{durum}]")
        self.secili_index = None

    def _secim_degisti(self, _evt):
        sel = self.liste.curselection()
        if not sel:
            return
        self.secili_index = sel[0]
        b = self.veri['bolgeler'][self.secili_index]
        for anahtar in ('isim', 'merkez_lat', 'merkez_lon', 'yaricap_m', 'guvenlik_payi_m'):
            self._alanlar[anahtar].delete(0, tk.END)
            self._alanlar[anahtar].insert(0, str(b.get(anahtar, '')))
        self._aktif_var.set(bool(b.get('aktif', True)))

    def _formdan_oku(self):
        """Form alanlarini okuyup dogrular. Hata varsa None doner ve
        kullaniciya ACIK bir mesaj gosterir (CLAUDE.md #32: hatayi gizleme)."""
        isim = self._alanlar['isim'].get().strip()
        if not isim:
            messagebox.showerror('Eksik bilgi', 'Isim bos olamaz.')
            return None
        try:
            lat = float(self._alanlar['merkez_lat'].get())
            lon = float(self._alanlar['merkez_lon'].get())
            yaricap = float(self._alanlar['yaricap_m'].get())
            pay = float(self._alanlar['guvenlik_payi_m'].get())
        except ValueError:
            messagebox.showerror(
                'Gecersiz sayi', 'Enlem/boylam/yaricap/pay gecerli bir sayi olmali.')
            return None
        if yaricap <= 0:
            messagebox.showerror('Gecersiz yaricap', 'Yaricap 0\'dan buyuk olmali.')
            return None
        if pay < 0:
            messagebox.showerror('Gecersiz pay', 'Guvenlik payi negatif olamaz.')
            return None
        return {
            'isim': isim, 'merkez_lat': lat, 'merkez_lon': lon,
            'yaricap_m': yaricap, 'guvenlik_payi_m': pay,
            'aktif': bool(self._aktif_var.get()),
        }

    def _ekle(self):
        yeni = self._formdan_oku()
        if yeni is None:
            return
        if any(b['isim'] == yeni['isim'] for b in self.veri['bolgeler']):
            messagebox.showerror('Isim zaten var', f"'{yeni['isim']}' isimli bolge zaten mevcut.")
            return
        self.veri['bolgeler'].append(yeni)
        self.kirli = True
        self._listeyi_tazele()
        self._durum(f"Eklendi: {yeni['isim']} (KAYDEDILMEDI -- Kaydet'e bas)")

    def _guncelle(self):
        if self.secili_index is None:
            messagebox.showinfo('Secim yok', 'Once listeden bir bolge sec.')
            return
        yeni = self._formdan_oku()
        if yeni is None:
            return
        eski_isim = self.veri['bolgeler'][self.secili_index]['isim']
        if yeni['isim'] != eski_isim and any(
                b['isim'] == yeni['isim'] for b in self.veri['bolgeler']):
            messagebox.showerror('Isim zaten var', f"'{yeni['isim']}' isimli bolge zaten mevcut.")
            return
        self.veri['bolgeler'][self.secili_index] = yeni
        self.kirli = True
        self._listeyi_tazele()
        self._durum(f"Guncellendi: {yeni['isim']} (KAYDEDILMEDI -- Kaydet'e bas)")

    def _sil(self):
        if self.secili_index is None:
            messagebox.showinfo('Secim yok', 'Once listeden bir bolge sec.')
            return
        b = self.veri['bolgeler'].pop(self.secili_index)
        self.kirli = True
        self._listeyi_tazele()
        self._durum(f"Silindi: {b['isim']} (KAYDEDILMEDI -- Kaydet'e bas)")

    def _aktif_pasif_degistir(self):
        sel = self.liste.curselection()
        if not sel:
            messagebox.showinfo('Secim yok', 'Once listeden bir bolge sec.')
            return
        b = self.veri['bolgeler'][sel[0]]
        b['aktif'] = not b.get('aktif', True)
        self.kirli = True
        self._listeyi_tazele()
        self.liste.selection_set(sel[0])
        self._durum(
            f"{b['isim']} -> {'AKTIF' if b['aktif'] else 'pasif'} "
            f"(KAYDEDILMEDI -- Kaydet'e bas)")

    def _durum(self, metin):
        self.durum_etiketi.config(text=metin)


def main():
    ap = argparse.ArgumentParser(description='HSS bolgeleri icin sade bir duzenleme arayuzu')
    ap.add_argument('--dosya', default=None, help='hss_bolgeleri.json yolu (verilmezse paket icindeki varsayilan)')
    args, _ = ap.parse_known_args()

    dosya_yolu = args.dosya or _varsayilan_dosya_yolu()
    uygulama = HssBolgeDuzenleyici(dosya_yolu)
    uygulama.mainloop()


if __name__ == '__main__':
    main()
